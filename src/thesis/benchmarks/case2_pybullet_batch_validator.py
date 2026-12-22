"""Bounded DIRECT adapter for one explicitly assigned Case 2 task per batch.

Uses private diagnostic module instances; never patches production globals.
Wall budget is cooperative between bounded existing IK/collision operations.
No continuous-clearance, dynamics, timing or whole-assembly certificate.
"""
import copy
from dataclasses import asdict, dataclass, replace
import importlib.util
import json
import math
import threading
from pathlib import Path
import time

ROOT = Path(__file__).resolve().parents[3]
LAYOUT_KEY = 'opposite_ur5e_shift20mm_candidate'


@dataclass(frozen=True)
class MotionBudget:
    max_ik_trials: int = 156
    max_trials_per_endpoint: int = 26
    max_cad_verifications: int = 32
    max_segments: int = 8
    max_samples: int = 512
    max_wall_time_s: float = 30.
    progress_every_samples: int = 32

    def __post_init__(self):
        for name, value in asdict(self).items():
            if name == 'max_wall_time_s':
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                    raise ValueError('max_wall_time_s must be positive and finite')
            elif type(value) is not int or value <= 0:
                raise ValueError(name + ' must be a positive integer')


class BudgetExhausted(RuntimeError):
    pass


def _private(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _response(request, status, evidence):
    check = {'status': status, 'evidence': evidence}
    # Unfinished path cannot establish waiting/temporal coverage either.
    secondary = check if status == 'pass' else {'status': 'not_run', 'evidence': {'reason': 'task_not_completed'}}
    return {'tasks': {t['task_id']: copy.deepcopy(check) for t in request['tasks']},
            'waits': copy.deepcopy(secondary), 'temporal': copy.deepcopy(secondary)}


def measured_issues(snapshot):
    """Only negative-distance witnesses, never overlapping bounds alone."""
    collision = snapshot['collisions']
    result = []
    for issue in collision['unexpected']:
        distance = issue.get('distance_m', issue.get('minimum_distance_m'))
        if issue.get('classification') == 'CAD_volumetric_collision' and issue.get('intersection_volume_mm3', 0) > 0:
            result.append(copy.deepcopy(issue))
        elif isinstance(distance, (int, float)) and distance < 0:
            result.append(copy.deepcopy(issue))
        elif issue.get('category') in ('self', 'other_HOME_self'):
            report = (collision.get('self_collision', {'pairs': collision.get('self_contacts', [])}) if issue['category'] == 'self' else
                      snapshot['piece_state']['other_robot_HOME_collision'].get('self_collision', {'pairs': []}))
            for pair in report['pairs']:
                if pair.get('pair', pair.get('links')) == issue['pair'] and pair.get('minimum_distance_m', 0) < 0:
                    result.append({**copy.deepcopy(issue), 'measured_contact': copy.deepcopy(pair)})
    return result


def single_task_scope(request):
    """Cheap request consistency gate, including exact piece inventory and DAG."""
    from thesis.benchmarks.case2_candidate import TASKS, ROBOTS, RESOURCES
    tasks = request.get('tasks', [])
    if (request.get('schema') != 'case2_motion_batch_request_v1' or len(tasks) != 1
        or request.get('execution_mode') != 'single' or type(request.get('batch_index')) is not int
        or request['batch_index'] < 0 or request.get('release_policy') != 'deterministic_exact_goal_pose'):
        return False
    task = tasks[0]
    pid, robot = task.get('part'), task.get('robot')
    if (pid not in TASKS or task.get('task_id') != pid or robot not in ROBOTS
        or request.get('idle_robots') != [r for r in ROBOTS if r != robot]
        or request.get('waiting_state') != task.get('start_state') or task.get('start_state') != task.get('end_state')
        or task.get('end_state') != 'HOME_open_empty'
        or task.get('base_resource') != robot + '_base' or task.get('source_resource') != 'source_' + pid
        or task.get('fixture_resource') != 'assembly_fixture' or set(request.get('layout', {})) != set(RESOURCES)):
        return False
    installed = request.get('installed_before_batch', [])
    inventory = request.get('inventory_before_batch', {})
    parts = ('P0', *TASKS)
    if (not isinstance(installed, list) or any(p not in parts for p in installed)
        or len(set(installed)) != len(installed) or 'P0' not in installed or pid in installed
        or inventory != {p: 'installed_goal' if p in installed else 'source' for p in parts}):
        return False
    manifest = ROOT / 'assets/case2/electronic_control_box/v2_1_1/design_manifest.json'
    records = {p['id']: p for p in json.loads(manifest.read_text())['parts']}
    return all(set(records[p]['predecessors']) <= set(installed) for p in [*installed, pid])


class PyBulletSingleTaskBatchValidator:
    """BatchMotionValidator implementation; imports PyBullet only on dispatch.

    Existing collision policies / sampling resolution / IK parameters unchanged.
    `path_search_exhausted` is the evaluator wire status for `search_exhausted`.
    A rejected branch is not proof that every possible path collides.
    """
    def __init__(self, *, budget=None, source_urdf=None, source_zip=None, progress=print, detour_budget=None):
        self.budget = budget if budget is not None else MotionBudget()
        if not isinstance(self.budget, MotionBudget):
            raise TypeError('budget must be MotionBudget')
        if detour_budget is not None:
            from thesis.benchmarks.case2_joint_detour import DetourBudget
            if not isinstance(detour_budget, DetourBudget):
                raise TypeError('detour_budget must be DetourBudget or None')
        self.detour_budget = detour_budget
        self.source_urdf = Path(source_urdf) if source_urdf else Path.home() / 'Downloads/fanuc_crx_10ia_l.urdf'
        self.source_zip = Path(source_zip) if source_zip else Path.home() / 'Downloads/visual.zip'
        self.progress = (lambda msg: print(msg, flush=True)) if progress is print else progress
        self.requests = []

    def validate_batch(self, request, *, checkpoint=None):
        self.requests.append(copy.deepcopy(request))
        started = time.perf_counter()
        stats = {'ik_trials': 0, 'branches': 0, 'cad_verifications': 0, 'segments': 0, 'completed_segments': 0,
                 'samples': 0, 'endpoint_samples': 0, 'segment_samples': 0, 'home_samples': 0, 'resume_samples': 0}
        context = {'stage': 'setup', 'segment': None}
        witnesses, rejections, edges = [], [], []
        final_response = None
        worker = cad = fallback = None
        resume = None
        seeded_CAD = 0
        inventory_before = copy.deepcopy(request.get('inventory_before_batch', {}))
        task_id = request.get('tasks', [{}])[0].get('task_id', 'unknown') if request.get('tasks') else 'unknown'
        evidence = {'backend': 'PyBullet_DIRECT', 'scope': 'single_task_batch', 'task_id': task_id,
            'inventory_before': inventory_before,
            'budget': asdict(self.budget), 'computation': stats,
            'joint_detour': {'enabled': self.detour_budget is not None,
                            'per_edge_budget': asdict(self.detour_budget) if self.detour_budget else None},
            'seed_policy': 'First max_trials_per_endpoint proposals in existing deterministic order at each endpoint',
            'branches_definition': 'IK proposals yielded by existing seed/branch enumeration; not deduplicated geometric roots', 'collision_witnesses': witnesses,
            'rejected_samples': rejections, 'segments': edges, 'request_layout': copy.deepcopy(request['layout']),
            'versions': {'scene': 'v2', 'frames': 'v2', 'release': 'deterministic_exact_goal_pose'},
            'limitations': ['Sampled static collision checks; no between-sample clearance certificate.',
                'No concurrent batch, timing, dynamics or whole-assembly feasibility established.']}

        def emit(message):
            if self.progress is not None:
                self.progress(message)

        def guard(counter=None, limit=None):
            if evidence.get('CAD_budget_limit_reached'):
                raise BudgetExhausted(evidence['CAD_budget_limit_reached'])
            if time.perf_counter() - started >= self.budget.max_wall_time_s:
                raise BudgetExhausted('max_wall_time_s')
            if counter is not None and stats[counter] >= limit:
                raise BudgetExhausted('max_' + counter)

        def finish(status, reason):
            nonlocal final_response
            stats['wall_time_s'] = time.perf_counter() - started
            evidence['reason'] = reason
            evidence['inventory_after'] = copy.deepcopy(inventory_before)
            evidence['inventory_committed'] = status == 'pass'
            evidence['inventory_update_count'] = int(status == 'pass')
            if status == 'pass':
                evidence['inventory_after'][task_id] = 'installed_goal'
            evidence['inventory_transitions'] = ([{'task_id': task_id,
                'before': copy.deepcopy(inventory_before), 'after': copy.deepcopy(evidence['inventory_after'])}]
                if status == 'pass' else [])
            if resume is not None:
                historical = resume['evidence']['computation']
                evidence['resume']['cumulative_computation'] = {
                    'segments': historical['segments'] + stats['segments'],
                    'samples': historical['samples'] + stats['samples'],
                    'cad_verifications': historical['cad_verifications'] + stats['cad_verifications'],
                    'ik_trials': historical['ik_trials'] + stats['ik_trials'],
                    'scope': 'Historical prefix run plus continuation; both include endpoint/boundary queries'}
            if cad is not None:
                evidence['CAD'] = cad.stats()
                evidence['CAD_fallback'] = fallback.stats()
                if seeded_CAD:
                    evidence['CAD']['cache_entry_count'] = evidence['CAD']['CAD_verifications']
                    evidence['CAD']['reused_goal_entries'] = seeded_CAD
                    evidence['CAD']['CAD_verifications'] = stats['cad_verifications']
                    evidence['CAD']['stored_boolean_operations'] = evidence['CAD']['completed_boolean_operations']
                    evidence['CAD']['completed_boolean_operations'] -= 2 * seeded_CAD
            evidence['last_context'] = copy.deepcopy(context)
            emit(task_id + ' DONE ' + status + ' ' + json.dumps(stats, sort_keys=True))
            final_response = _response(request, status, evidence)
            return final_response

        tasks = request.get('tasks', [])
        supported = single_task_scope(request)
        if not supported:
            return finish('not_run', 'unsupported_batch_scope')
        emit(task_id + ' START DIRECT budget=' + json.dumps(asdict(self.budget), sort_keys=True))
        try:
            # Lazy imports preserve evaluator/domain rejection without importing Bullet.
            from thesis.benchmarks import case2_endpoint_ik, case2_sampled_joint_path
            from thesis.benchmarks.case2_fanuc_proxy_pybullet import temporary_derivative, digest
            from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
            helper = _private('_single_home', ROOT / 'scripts/case2/diagnostics/preview_case2_dual_robot_cell.py')
            api = _private('_single_ik', case2_endpoint_ik.__file__)
            sampler = _private('_single_sampler', case2_sampled_joint_path.__file__)
            release = _private('_single_release', ROOT / 'scripts/case2/diagnostics/case2_exact_goal_release.py')
            scene = api.build_case2_static_scene('v2')
            # Other resource relocation is deliberately outside this adapter's scope.
            for name, pose in request['layout'].items():
                if name.endswith('_base'):
                    continue
                transform = scene['frames']['fixture' if name == 'assembly_fixture' else name]
                if pose != {'x': transform[0][3], 'y': transform[1][3], 'yaw': 0.}:
                    return finish('not_run', 'unsupported_non_nominal_resource_pose:' + name)
            for key in ('base', 'source', 'fixture'):
                if tasks[0][key + '_pose'] != request['layout'][tasks[0][key + '_resource']]:
                    return finish('not_run', 'inconsistent_task_layout:' + key)
            original_lookup = helper.base_poses
            original_poses = original_lookup('opposite')
            poses = tuple(((request['layout'][robot+'_base']['x'], request['layout'][robot+'_base']['y'], original_poses[i][0][2]),
                           (0., 0., request['layout'][robot+'_base']['yaw'])) for i, robot in enumerate(('UR5e', 'Fanuc')))
            helper.base_poses = lambda name: poses if name == LAYOUT_KEY else original_lookup(name)
            api.home_helpers = lambda: helper
            physical_tasks, frames = api.endpoint_tasks(scene)
            matches = [t for t in physical_tasks if t['part'] == tasks[0]['part']
                       and t['robot'] == tasks[0]['robot'] and t['variant'] == tasks[0]['grasp_variant']]
            if len(matches) != 1:
                return finish('not_run', 'unsupported_task_robot_variant')
            task = matches[0]
            evidence['selected_task'] = copy.deepcopy(task)
            evidence['versions']['active_tool'] = task['tool']
            evidence['installed_parts'] = list(request['installed_before_batch'])
            if task['part'] == 'P3':
                cad_module = _private('_single_cad', ROOT / 'scripts/case2/diagnostics/case2_p3_p0_cad_fallback.py')
                worker = cad_module.CADWorker()
                original_verify = worker.verify_pair
                def verify_pair(*args):
                    try:
                        guard('cad_verifications', self.budget.max_cad_verifications)
                    except BudgetExhausted as exc:
                        evidence['CAD_budget_limit_reached'] = str(exc)
                        raise
                    stats['cad_verifications'] += 1
                    outcome = []
                    def invoke():
                        try:
                            outcome.append((True, original_verify(*args)))
                        except Exception as exc:
                            outcome.append((False, exc))
                    thread = threading.Thread(target=invoke, daemon=True)
                    thread.start()
                    thread.join(max(0., self.budget.max_wall_time_s - (time.perf_counter() - started)))
                    if thread.is_alive():
                        if worker.process is not None and worker.process.poll() is None:
                            worker.process.kill()
                        thread.join(1.)
                        evidence['CAD_budget_limit_reached'] = 'max_wall_time_s'
                        raise BudgetExhausted('max_wall_time_s')
                    if not outcome[0][0]:
                        raise outcome[0][1]
                    return outcome[0][1]
                worker.verify_pair = verify_pair
                cad = release.NamedCADCache(worker)
                fallback = cad_module.P3AssemblyFallback(cad)
            records = {r['id']: r for r in json.loads((ROOT / frames['manifest_path']).read_text())['parts']}
            tool_path = ROOT / json.loads((ROOT / 'assets/case2/task_frames/fanuc_lateral_candidates_v2.json').read_text())['tool_config']
            tool = json.loads(tool_path.read_text())
            evidence['versions']['tool'] = tool['tool_version']
            evidence['input_sha256'] = {**scene['source_sha256'], **request.get('domain_input_sha256', {}),
                **{str(path.relative_to(ROOT)).replace('\\', '/'): digest(path) for path in (tool_path, ROOT / frames['manifest_path'])}}
            if checkpoint is not None:
                from thesis.benchmarks.case2_task_continuation import validate_checkpoint, seed_goal_CAD
                if task['part'] != 'P3':
                    return finish('not_run', 'checkpoint_scope_requires_P3')
                resume = validate_checkpoint(checkpoint, request, task, digest)
                seeded_CAD = seed_goal_CAD(cad, resume, release)
                evidence['resume'] = {k: copy.deepcopy(v) for k, v in resume.items() if k not in ('prefix', 'event', 'evidence')}
                evidence['resume']['reused_segment_count'] = len(resume['prefix'])
                evidence['resume']['historical_computation'] = copy.deepcopy(resume['evidence']['computation'])
                evidence['resume']['historical_CAD'] = copy.deepcopy(resume['evidence']['CAD'])
            sources = helper.resolve_fanuc_inputs(self.source_urdf, self.source_zip)
            guard()
            with temporary_derivative(*sources, tool_config_path=tool_path) as (path, metadata):
                evidence['proxy_build'] = metadata
                with direct_connection() as client:
                    loaded = load_case2_static_scene(scene)
                    robots = helper.load_home_robots(LAYOUT_KEY, path, client)
                    evidence['mapping'] = api.validate_mapping(LAYOUT_KEY, robots, tool)
                    evidence['effective_base_poses'] = poses
                    # Preserve the existing passive self-query's distances; no second query.
                    passive_self = {}
                    other_label = 'Fanuc' if task['robot'] == 'UR5e' else 'UR5e'
                    def capture(original):
                        def inspect(state, *args, **kwargs):
                            row = original(state, *args, **kwargs)
                            if state['body'] == robots[other_label]['body']:
                                passive_self.update(copy.deepcopy(row))
                            return row
                        return inspect
                    helper.ur5e_self_report = capture(helper.ur5e_self_report)
                    api.corrected_endpoint_self_report = capture(api.corrected_endpoint_self_report)
                    world = sampler.TaskScene(api, scene, loaded, robots, task, records)
                    world.installed = list(request['installed_before_batch'])
                    original_check = world.check

                    def checked(*args, **kwargs):
                        nonlocal released_body_pose
                        guard('samples', self.budget.max_samples)
                        stats['samples'] += 1
                        stats[context['stage'] + '_samples'] += 1
                        snapshot = original_check(*args, **kwargs)
                        if fallback is not None and context['stage'] == 'segment':
                            phase = args[1] if len(args) > 1 else kwargs['phase']
                            attachment = args[3] if len(args) > 3 else kwargs.get('attachment')
                            snapshot = fallback.apply_installed(snapshot, task['part'], phase, attachment,
                                                                 scene['goal_transforms'], world.installed)
                        phase = args[1] if len(args) > 1 else kwargs['phase']
                        if resume is not None and phase == 'released':
                            import pybullet as p
                            part_pose = p.getBasePositionAndOrientation(loaded['object_ids'][task['part']])
                            fingers = [p.getJointState(robots['UR5e']['body'], i)[0] for i in api.UR_CFG.gripper_joint_indices]
                            exact_goal = snapshot['piece_state']['part_world_transform'] == world.goal.tolist()
                            stationary = released_body_pose is None or part_pose == released_body_pose
                            open_tool = fingers == list(api.UR_CFG.gripper_open_positions)
                            if released_body_pose is None:
                                released_body_pose = part_pose
                            snapshot['released_state_audit'] = {'goal_matrix_exact': exact_goal,
                                'body_pose_unchanged': stationary, 'body_pose_world': part_pose,
                                'HandE_open': open_tool, 'measured_finger_positions_m': fingers}
                            if not exact_goal or not stationary or not open_tool:
                                snapshot['collision_free'] = snapshot['collisions']['collision_free'] = False
                                snapshot['collisions']['unexpected'].append({'category': 'post_release_state_invariant',
                                    'goal_matrix_exact': exact_goal, 'body_pose_unchanged': stationary, 'HandE_open': open_tool})
                        if passive_self:
                            context_home = snapshot['piece_state']['other_robot_HOME_collision']
                            snapshot['piece_state']['other_robot_HOME_collision'] = {
                                **context_home, 'self_collision': copy.deepcopy(passive_self)}
                        if not snapshot['collision_free']:
                            rejection = {'context': copy.deepcopy(context), 'snapshot': copy.deepcopy(snapshot)}
                            rejections.append(rejection)
                            hits = measured_issues(snapshot)
                            if hits:
                                witnesses.append({**rejection, 'measured_issues': hits})
                        if stats['samples'] % self.budget.progress_every_samples == 0:
                            emit(task_id + ' PROGRESS ' + json.dumps({**stats, **context}, sort_keys=True))
                        if self.detour_budget is not None:
                            evidence['last_checked_sample'] = sampler.compact_sample(snapshot)
                        guard()
                        return snapshot
                    released_body_pose = None
                    world.check = checked
                    if resume is None:
                        context['stage'] = 'home'
                        world.reset('source')
                        home = world.check(world.active['home_joints_rad'], 'source', False)
                        evidence['initial_HOME'] = sampler.compact_sample(home)
                        if not home['collision_free']:
                            return finish('collision' if measured_issues(home) else 'geometry_unresolved', 'mandatory_HOME_check_failed')
                    original_candidates = api.candidate_solutions

                    def candidates(*args, **kwargs):
                        # The bounded loop truncates endpoint seeds without computing an extra seed.
                        trials = iter(original_candidates(*args, **kwargs))
                        for _ in range(self.budget.max_trials_per_endpoint):
                            guard('ik_trials', self.budget.max_ik_trials)
                            try:
                                trial = next(trials)
                            except StopIteration:
                                return
                            stats['ik_trials'] += 1
                            stats['branches'] += 1  # Numerical IK proposals, not distinct geometric roots.
                            yield trial
                    api.candidate_solutions = candidates
                    original_edge = release.validate_edge

                    def primitive(w, start, end, attachment, max_step):
                        guard('segments', self.budget.max_segments)
                        stats['segments'] += 1
                        row = original_edge(w, start, end, attachment, max_step, cad=cad)
                        stats['completed_segments'] += 1
                        failure = row.get('first_failed_sample')
                        if failure:
                            rejection = {'context': copy.deepcopy(context), 'snapshot': copy.deepcopy(failure)}
                            rejections.append(rejection)  # Includes post-release CAD errors after the raw query.
                            hits = measured_issues(failure)
                            if hits:
                                witnesses.append({**rejection, 'measured_issues': hits})
                        guard()
                        return row

                    def edge(w, start, end, attachment, max_step):
                        context.update(stage='segment', segment=[start['name'], end['name']])
                        if self.detour_budget is None:
                            row = primitive(w, start, end, attachment, max_step)
                        else:
                            from thesis.benchmarks.case2_joint_detour import search_joint_detour, connection_row
                            guard('samples', self.budget.max_samples)
                            guard('segments', self.budget.max_segments)
                            remaining = replace(self.detour_budget,
                                max_collision_checks=min(self.detour_budget.max_collision_checks,
                                                         self.budget.max_samples-stats['samples']),
                                max_wall_time_s=min(self.detour_budget.max_wall_time_s,
                                    self.budget.max_wall_time_s-(time.perf_counter()-started)))
                            searched = search_joint_detour(w, start, end, attachment, budget=remaining,
                                max_step=max_step, edge_validator=primitive, stop_exceptions=(BudgetExhausted,))
                            row = connection_row(searched)
                            edges.append(row)  # Retain partial searches before propagating a task cap.
                            if searched.get('task_budget_stop'):
                                raise BudgetExhausted(searched['reason'])
                            guard()
                            if searched['status'] != 'pass':
                                guard('samples', self.budget.max_samples)
                            return row
                        edges.append(row)
                        return row
                    sampler.validate_edge = edge
                    context['stage'] = 'endpoint'
                    if resume is None:
                        result = sampler.search_task(world)
                    else:
                        from thesis.benchmarks.case2_task_continuation import continue_after_release
                        result = continue_after_release(world, sampler, release, cad, resume, edge, context, evidence, guard)
                        failed = evidence.get('resume_blocking_snapshot')
                        if failed:
                            rejections.append({'context': copy.deepcopy(context), 'snapshot': copy.deepcopy(failed)})
                            hits = measured_issues(failed)
                            if hits:
                                witnesses.append({'context': copy.deepcopy(context), 'snapshot': copy.deepcopy(failed), 'measured_issues': hits})
                    evidence['sampled_joint_path'] = result
                    evidence['search_termination'] = 'chain_found' if result['status'] == sampler.FOUND else 'finite_candidate_set_exhausted'
                    if result['status'] == sampler.FOUND:
                        return finish('pass', 'sampled_task_HOME_to_HOME_chain_found')
                    unresolved = any(any('unresolved' in str(i.get('classification', '')) or 'unproven' in str(i.get('classification', ''))
                                        for i in r['snapshot']['collisions']['unexpected']) for r in rejections)
                    return finish('geometry_unresolved' if unresolved else 'path_search_exhausted',
                                  'geometry_unresolved' if unresolved else 'search_exhausted')
        except BudgetExhausted as exc:
            evidence['budget_limit_reached'] = str(exc)
            evidence['search_termination'] = 'hard_budget_reached'
            return finish('path_search_exhausted', 'search_exhausted')
        except Exception as exc:
            evidence['error'] = {'type': type(exc).__name__, 'message': str(exc)}
            return finish('geometry_unresolved', 'physical_validation_error')
        finally:
            if worker is not None:
                worker.close()
            # Include context-manager cleanup in retained wall time.
            if final_response is not None:
                for check in [*final_response['tasks'].values(), final_response['waits'], final_response['temporal']]:
                    if 'computation' in check.get('evidence', {}):
                        elapsed = time.perf_counter() - started
                        check['evidence']['computation']['wall_time_s'] = elapsed
                        if resume is not None:
                            check['evidence']['resume']['cumulative_computation']['wall_time_s_sum'] = (
                                resume['evidence']['computation']['wall_time_s'] + elapsed)


# Backwards-compatible name, same implementation (no separate P1 branch).
PyBulletP1BatchValidator = PyBulletSingleTaskBatchValidator
