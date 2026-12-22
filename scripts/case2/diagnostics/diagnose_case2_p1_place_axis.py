"""Replay one recorded P1 PLACE edge, then bounded warm-start task-axis descent."""
import argparse
import copy
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))

import numpy as np
import pybullet as p
from thesis.benchmarks import case2_sampled_joint_path as sampler
from thesis.benchmarks.case2_grasp_interfaces import link_transform
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest, temporary_derivative
from thesis.benchmarks.case2_pybullet_batch_validator import measured_issues
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
from check_case2_base_translation_candidate import candidate_api, PROPOSAL_PATH, CANDIDATE
from case2_exact_goal_release import validate_edge as release_edge

SOURCE = ROOT/'results/case2/joint_detour/p1_complete_seed7_budget120.json'


class LimitReached(RuntimeError):
    pass


@dataclass(frozen=True)
class AxisBudget:
    max_wall_time_s: float = 20.
    max_collision_checks: int = 600
    max_ik_calls: int = 120
    max_axis_steps: int = 60
    tcp_step_m: float = .002
    max_node_joint_step_rad: float = .05

    def __post_init__(self):
        for name in ('max_collision_checks', 'max_ik_calls', 'max_axis_steps'):
            if type(getattr(self, name)) is not int or getattr(self, name) <= 0:
                raise ValueError(name)
        for name in ('max_wall_time_s', 'tcp_step_m', 'max_node_joint_step_rad'):
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError(name)


def historical_cost(evidence):
    groups = {'prefix': [], 'pre_place_to_place': []}
    for index, edge in enumerate(evidence['segments']):
        key = 'pre_place_to_place' if (edge['from'], edge['to']) == ('pre_place', 'place') else 'prefix'
        search = edge['detour_search']
        direct = search['attempted_edges'][0]
        # A direct may also query a separate closure/release boundary.
        n_direct = len(direct.get('samples', [])) + int('boundary_event' in direct and 'snapshot' in direct['boundary_event'])
        count = search['computation']['collision_checks']
        groups[key].append({'edge_index': index, 'from': edge['from'], 'to': edge['to'],
            'to_candidate_id': edge['to_candidate'].get('id'),
            'wall_time_including_direct_s': search['computation']['wall_time_s'],
            'collision_checks': count, 'direct_collision_checks': n_direct,
            'fallback_collision_checks': count-n_direct,
            'fallback_wall_time_s': None})
    result = {}
    for key, rows in groups.items():
        result[key] = {'attempts': rows,
            **{name: sum(row[name] for row in rows) for name in ('wall_time_including_direct_s',
                'collision_checks', 'direct_collision_checks', 'fallback_collision_checks')}}
    result['other_checks'] = evidence['computation']['samples']-sum(result[k]['collision_checks'] for k in groups)
    result['timing_limit'] = 'Historical edges have one total timer, no per-primitive timer; fallback-only seconds cannot be recovered or inferred from fresh replay time.'
    return result


def verdict(snapshot):
    if snapshot['collision_free']:
        return 'pass'
    if measured_issues(snapshot):
        return 'measured_collision'
    return 'geometry_unresolved'


def axis_targets(task, step, max_steps):
    start = np.asarray(task['waypoints']['pre_place']['world_transform'], float)
    goal = np.asarray(task['waypoints']['place']['world_transform'], float)
    axis = np.asarray(task['insertion_axis_world'], float)
    if not np.isclose(np.linalg.norm(axis), 1., atol=1e-12, rtol=0):
        raise ValueError('Task axis must already be unit length')
    delta = goal[:3, 3]-start[:3, 3]
    distance = float(delta @ axis)
    if distance <= 0 or np.linalg.norm(delta-distance*axis) > 1e-12 or not np.array_equal(start[:3, :3], goal[:3, :3]):
        raise ValueError('Expected fixed-orientation task-axis descent')
    intervals = math.ceil(distance/step)
    if intervals > max_steps:
        raise LimitReached('max_axis_steps')
    targets = []
    for i in range(1, intervals+1):
        target = start.copy()
        target[:3, 3] += axis*distance*i/intervals
        if i == intervals:
            target = goal.copy()
        targets.append(target)
    return targets


class ObservedWorld:
    def __init__(self, world, budget):
        self._scene_world, self.budget = world, budget
        self.started = time.perf_counter()
        self.samples, self.ik_calls = [], 0

    def __getattr__(self, key):
        return getattr(self._scene_world, key)

    def guard(self):
        if time.perf_counter()-self.started >= self.budget.max_wall_time_s:
            raise LimitReached('max_wall_time_s')

    def check(self, q, phase, allow_contact, attachment=None, closed=False):
        self.guard()
        if len(self.samples) >= self.budget.max_collision_checks:
            raise LimitReached('max_collision_checks')
        raw = self._scene_world.check(q, phase, allow_contact, attachment, closed)
        if phase == 'carried':
            expected = np.asarray(raw['TCP_world']) @ np.asarray(attachment)
            if not np.array_equal(expected, raw['piece_state']['part_world_transform']):
                raise ValueError('Rigid attachment changed')
            if not closed or raw['piece_state']['part_at_nominal_goal']:
                raise ValueError('Premature release or open tool')
        item = copy.deepcopy(raw)
        item['diagnostic_sample_index'] = len(self.samples)
        item['query_phase'] = phase
        item['piece_goal_residual'] = self.api.pose_error(raw['piece_state']['part_world_transform'], self.goal)
        item['TCP_goal_residual'] = self.api.pose_error(raw['TCP_world'], self.task['waypoints']['place']['world_transform'])
        origin = np.asarray(self.task['waypoints']['pre_place']['world_transform'])[:3, 3]
        delta = np.asarray(raw['TCP_world'])[:3, 3]-origin
        axis = np.asarray(self.task['insertion_axis_world'])
        item['TCP_task_axis'] = {'travel_m': float(delta @ axis), 'lateral_error_m': float(np.linalg.norm(delta-axis*(delta @ axis)))}
        item['blocking_causes'] = copy.deepcopy(raw['collisions']['unexpected'])
        item['measured_issues'] = measured_issues(raw)
        self.samples.append(item)
        self.guard()
        return raw

    def cost(self):
        return {'collision_checks': len(self.samples), 'ik_calls': self.ik_calls,
                'wall_time_s': time.perf_counter()-self.started}


def warm_start(world, target, previous):
    """One previous-state seed, existing bounded proposal + DLS refinement; no restarts."""
    from thesis.benchmarks.industrial_kitting_pybullet import transform_to_pose
    position, orientation = transform_to_pose(target)
    low, high = np.asarray(world.limits).T
    world.api.set_joints(world.active, previous)
    results = []
    for refinement in (False, True):
        world.guard()
        if world.ik_calls >= world.budget.max_ik_calls:
            raise LimitReached('max_ik_calls')
        world.ik_calls += 1
        bounds = {} if refinement else dict(lowerLimits=low.tolist(), upperLimits=high.tolist(),
            jointRanges=(high-low).tolist(), restPoses=list(previous))
        q = list(p.calculateInverseKinematics(world.active['body'], world.active['tcp_link_index'], position, orientation,
            jointDamping=[world.api.SEARCH['fanuc_joint_damping']]*6,
            maxNumIterations=world.api.SEARCH['fanuc_refinement_iterations' if refinement else 'fanuc_max_iterations_per_seed'],
            residualThreshold=world.api.SEARCH['fanuc_residual_threshold'], **bounds)[:6])
        results.append(q)
        world.api.set_joints(world.active, q)
        world.guard()
    selected = sampler.nearest_representation(q, previous, world.limits)
    return selected, {'seed_joints_rad': list(previous), 'proposal_rad': results[0], 'refined_rad': q}


def descent(world, start, attachment, solve=warm_start):
    result = {'status': 'budget_exhausted', 'budget': asdict(world.budget), 'nodes': [], 'segments': [],
        'samples': world.samples, 'release_executed': False, 'first_rejected_sample': None}
    try:
        targets = axis_targets(world.task, world.budget.tcp_step_m, world.budget.max_axis_steps)
        world.reset('carried')
        initial = world.check(start['joint_solution'], 'carried', True, attachment, closed=True)
        if not initial['collision_free']:
            result.update(status=verdict(initial), first_rejected_sample=world.samples[-1])
            return result
        previous = list(start['joint_solution'])
        for index, target in enumerate(targets):
            world.guard()
            q, trial = solve(world, target, previous)
            row = {'axis_step': index+1, 'target_TCP_world': target.tolist(), 'ik': trial, 'joints_rad': q}
            result['nodes'].append(row)
            if q is None or not world.api.in_limits(q, world.limits):
                result.update(status='no_ik', reason='no_in_limit_representation')
                return result
            world.api.set_joints(world.active, q)
            actual = link_transform(world.active['body'], world.active['tcp_link_index'])
            row['FK_residual'] = world.api.pose_error(actual, target)
            row['within_limits'] = world.api.in_limits(q, world.limits)
            row['max_joint_delta_rad'] = float(np.max(np.abs(np.asarray(q)-previous)))
            if not world.api.fk_valid(row['FK_residual']) or row['max_joint_delta_rad'] > world.budget.max_node_joint_step_rad:
                result.update(status='no_ik', reason='FK_or_continuous_branch_not_found')
                return result
            before = len(world.samples)
            end = {'name': 'place' if index == len(targets)-1 else 'axis_step_'+str(index+1), 'joint_solution': list(q)}
            edge = release_edge(world, {**start, 'joint_solution': previous}, end, attachment, cad=None)
            # The original release validator is used ONLY for the actual final PLACE.
            result['segments'].append(edge)
            for sample in world.samples[before:]:
                sample['axis_step'] = index+1
            if not edge['segment_ok']:
                failed = edge['first_failed_sample']
                result.update(status=verdict(failed), first_rejected_sample=next(
                    (s for s in world.samples[before:] if s['joints_rad'] == failed['joints_rad'] and not s['collision_free']), world.samples[-1]))
                return result
            previous = list(q)
            if 'boundary_event' in edge:
                result['release_executed'] = edge['boundary_event'].get('executed', False)
        result['status'] = 'pass'
        return result
    except LimitReached as exc:
        result['reason'] = str(exc)
        return result
    finally:
        result['computation'] = world.cost()


def run(source, output):
    import subprocess
    source, output = Path(source).resolve(), Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output under results/')
    recorded = json.loads(source.read_text(encoding='utf-8'))
    evidence = recorded['response']['tasks']['P1']['evidence']
    prefix = evidence['segments'][:4]
    expected = [('HOME_start', 'pre_grasp'), ('pre_grasp', 'grasp'), ('grasp', 'retreat_pick'), ('retreat_pick', 'pre_place')]
    if [(r['from'], r['to']) for r in prefix] != expected or not all(r['segment_ok'] and all(s['collision_free'] for s in r['samples']) for r in prefix):
        raise ValueError('A recorded passing four-edge prefix is required')
    for a, b in zip(prefix, prefix[1:]):
        if a['to_candidate']['joint_solution'] != b['from_candidate']['joint_solution']:
            raise ValueError('Discontinuous recorded prefix')
    edge = evidence['segments'][4]
    if (edge['from'], edge['to']) != ('pre_place', 'place') or edge['from_candidate'] != prefix[-1]['to_candidate']:
        raise ValueError('Recorded pre-place branch mismatch')
    attachment = np.asarray(edge['T_TCP_part'])
    if not np.array_equal(attachment, prefix[-1]['T_TCP_part']):
        raise ValueError('Recorded transport attachment mismatch')
    protected = {**recorded['input_sha256'], **evidence['input_sha256']}
    for path, sha in protected.items():
        if digest(ROOT/path) != sha:
            raise ValueError('Protected input changed: '+path)
    protected[str(source)] = digest(source)
    protected[str(PROPOSAL_PATH)] = digest(PROPOSAL_PATH)
    api, helper = candidate_api(json.loads(PROPOSAL_PATH.read_text())['base_proposal'])
    scene = api.build_case2_static_scene('v2')
    tasks, frames = api.endpoint_tasks(scene)
    task = next(t for t in tasks if t['part'] == 'P1' and t['robot'] == 'Fanuc' and t['variant'] == 'nominal')
    if task != evidence['selected_task']:
        raise ValueError('Task inputs changed')
    records = {r['id']: r for r in json.loads((ROOT/frames['manifest_path']).read_text())['parts']}
    tool_path = ROOT/json.loads((ROOT/'assets/case2/task_frames/fanuc_lateral_candidates_v2.json').read_text())['tool_config']
    sources = helper.resolve_fanuc_inputs(Path.home()/'Downloads/fanuc_crx_10ia_l.urdf', Path.home()/'Downloads/visual.zip')
    report = {'schema': 'case2_P1_place_axis_diagnostic_v1', 'source_report': str(source), 'source_sha256': digest(source),
        'scope': 'Only recorded pre_place -> place; four prior edges read, never replayed; no detour search',
        'recorded_start': edge['from_candidate'], 'recorded_place': edge['to_candidate'], 'T_TCP_part': attachment.tolist(),
        'historical_cost': historical_cost(evidence), 'input_sha256': protected,
        'inventory_before': evidence['inventory_before'], 'inventory_committed': False, 'P1_complete': False,
        'implementation_sha256': digest(Path(__file__))}
    with temporary_derivative(*sources, tool_config_path=tool_path) as (path, metadata):
        report['proxy_build'] = metadata
        with direct_connection() as client:
            loaded = load_case2_static_scene(scene)
            robots = helper.load_home_robots(CANDIDATE, path, client)
            mapping = api.validate_mapping(CANDIDATE, robots, json.loads(tool_path.read_text()))
            if any(mapping[r]['T_world_base'] != evidence['mapping'][r]['T_world_base'] for r in robots):
                raise ValueError('Base transform changed')
            world = sampler.TaskScene(api, scene, loaded, robots, task, records)
            world.installed = evidence['installed_parts']
            direct = ObservedWorld(world, AxisBudget(max_wall_time_s=5., max_collision_checks=128))
            print('P1 recorded pre_place -> place DIRECT only', flush=True)
            direct_result = {'samples': direct.samples, 'budget': asdict(direct.budget)}
            try:
                checked = release_edge(direct, edge['from_candidate'], edge['to_candidate'], attachment, cad=None)
                direct_result.update(edge=checked, status='pass' if checked['segment_ok'] else verdict(checked['first_failed_sample']))
                if not checked['segment_ok']:
                    direct_result['first_rejected_sample'] = next(s for s in direct.samples if not s['collision_free'])
                    old = edge['detour_search']['attempted_edges'][0]['first_failed_sample']
                    direct_result['matches_recorded_failure'] = all(checked['first_failed_sample'][k] == old[k] for k in ('joints_rad', 'TCP_world', 'alpha', 'sample_index'))
            except LimitReached as exc:
                direct_result.update(status='budget_exhausted', reason=str(exc))
            direct_result['computation'] = direct.cost()
            report['direct'] = direct_result
            print('P1 task-axis descent, warm-start recorded pre_place branch', flush=True)
            observed = ObservedWorld(world, AxisBudget())
            report['axis_descent'] = descent(observed, edge['from_candidate'], attachment)
    report['protected_inputs_unchanged'] = all(digest(ROOT/key) == sha for key, sha in protected.items())
    if not report['protected_inputs_unchanged']:
        raise RuntimeError('Protected inputs changed')
    report['inventory_after'] = evidence['inventory_before']
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({key: {'status': report[key]['status'], 'computation': report[key]['computation'],
        'first_rejected_sample': {k: report[key].get('first_rejected_sample', {}).get(k) for k in (
            'diagnostic_sample_index', 'blocking_causes', 'piece_goal_residual', 'TCP_goal_residual', 'TCP_task_axis')}}
        for key in ('direct', 'axis_descent')}, indent=2), flush=True)
    print('REPORT', output, flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=SOURCE)
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/joint_detour/p1_pre_place_axis_diagnostic.json')
    args = parser.parse_args()
    run(args.source, args.output)
