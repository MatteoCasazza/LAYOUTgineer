"""One persistent DIRECT scene for case2_cycle_v2; no TaskScene HOME resets."""
import copy
from contextlib import ExitStack
from dataclasses import replace
import importlib.util
import json
from pathlib import Path
import sys
import time
import threading

import numpy as np
import pybullet as p

from thesis.benchmarks.case2_cycle_v2 import CycleStop
from thesis.benchmarks.case2_pybullet_batch_validator import ROOT, LAYOUT_KEY, _private, measured_issues
from thesis.benchmarks.case2_candidate import ROBOTS


class PyBulletCycleSession:
    def __init__(self, candidate, ledger, *, source_urdf=None, source_zip=None):
        self.candidate, self.ledger = copy.deepcopy(candidate), ledger
        self.source_urdf = Path(source_urdf or Path.home()/'Downloads/fanuc_crx_10ia_l.urdf')
        self.source_zip = Path(source_zip or Path.home()/'Downloads/visual.zip')
        self.stack = ExitStack()
        self.nominal_lip_contact = None
        self.cad_workers = []
        self.p1_cad = None
        self.p3_cad = self.p3_fallback = None

    def __enter__(self):
        from thesis.benchmarks import case2_endpoint_ik
        from thesis.benchmarks.case2_fanuc_proxy_pybullet import temporary_derivative, PROXY_PATH
        from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
        try:
            self.api = _private('_cycle_v2_ik', case2_endpoint_ik.__file__)
            helper = _private('_cycle_v2_home', ROOT/'scripts/case2/diagnostics/preview_case2_dual_robot_cell.py')
            original = helper.base_poses
            nominal = original('opposite')
            poses = tuple(((self.candidate['layout'][r+'_base']['x'], self.candidate['layout'][r+'_base']['y'], nominal[i][0][2]),
                (0., 0., self.candidate['layout'][r+'_base']['yaw'])) for i, r in enumerate(ROBOTS))
            helper.base_poses = lambda name: poses if name == LAYOUT_KEY else original(name)
            self.api.home_helpers = lambda: helper
            self.scene = self.api.build_case2_static_scene('v2')
            for name, pose in self.candidate['layout'].items():
                if name.endswith('_base'): continue
                actual = self.scene['frames']['fixture' if name == 'assembly_fixture' else name]
                if pose != {'x': actual[0][3], 'y': actual[1][3], 'yaw': 0.}:
                    raise CycleStop('unsupported_non_nominal_resource:'+name, 'incomplete')
            tasks, frames = self.api.endpoint_tasks(self.scene)
            self.tasks = {}
            for pid, assignment in self.candidate['allocation'].items():
                self.tasks[pid] = next(t for t in tasks if t['part'] == pid and t['robot'] == assignment['robot'] and t['variant'] == assignment['grasp_variant'])
            self.representative = {r: next(t for t in tasks if t['robot'] == r) for r in ROBOTS}
            self.records = {r['id']: r for r in json.loads((ROOT/frames['manifest_path']).read_text())['parts']}
            tool_path = ROOT/json.loads((ROOT/'assets/case2/task_frames/fanuc_lateral_candidates_v2.json').read_text())['tool_config']
            self.tool, self.proxy = json.loads(tool_path.read_text()), json.loads(PROXY_PATH.read_text())
            sources = helper.resolve_fanuc_inputs(self.source_urdf, self.source_zip)
            path, self.proxy_build = self.stack.enter_context(temporary_derivative(*sources, tool_config_path=tool_path))
            client = self.stack.enter_context(direct_connection())
            self.loaded = load_case2_static_scene(self.scene)
            self.robots = helper.load_home_robots(LAYOUT_KEY, path, client)
            self.mapping = self.api.validate_mapping(LAYOUT_KEY, self.robots, self.tool)
            self.homes = {r: list(self.robots[r]['home_joints_rad']) for r in ROBOTS}
            self.goals = copy.deepcopy(self.scene['goal_transforms'])
            self.limits = {r: self.api.joint_limits(self.robots[r]) for r in ROBOTS}
            self.release = _private('_cycle_v2_release', ROOT/'scripts/case2/diagnostics/case2_exact_goal_release.py')
            # Existing audited rule, isolated from production/v1 globals.
            directory = str(ROOT/'scripts/case2/diagnostics')
            sys.path.insert(0, directory)
            try:
                self.lip = _private('_cycle_v2_lip', Path(directory)/'check_case2_p1_release_contact.py')
                self.p1_cad_module = _private('_cycle_v2_P1_CAD', Path(directory)/'case2_p1_p0_cad_fallback.py')
                self.p3_cad_module = _private('_cycle_v2_P3_CAD', Path(directory)/'case2_p3_p0_cad_fallback.py')
            finally:
                sys.path.remove(directory)
            return self
        except Exception:
            self.stack.close()
            raise

    def __exit__(self, *args):
        for worker in self.cad_workers: worker.close()
        return self.stack.__exit__(*args)

    def initial_state(self):
        return {'schema': 'case2_persistent_state_v2', 'time_s': 0.,
            'robots': {r: {'joints_rad': list(self.homes[r]), 'tool_closed': False, 'holding': None, 'stage': 'HOME_start'} for r in ROBOTS},
            'parts': {obj['name']: {'phase': 'released' if obj['name'] == 'P0' else 'source',
                'world_transform': copy.deepcopy(self.goals[obj['name']] if obj['name'] == 'P0' else obj['world_transform']),
                'holder': None, 'attachment': None} for obj in self.scene['physical_objects'] if obj['name'].startswith('P')},
            'inventory': {pid: 'installed_goal' if pid == 'P0' else 'source' for pid in self.records}}

    def apply(self, state):
        from thesis.benchmarks.case2_grasp_interfaces import link_transform
        for robot in ROBOTS:
            arm = state['robots'][robot]
            if not self.api.in_limits(arm['joints_rad'], self.limits[robot]):
                raise CycleStop('joint_limits:'+robot, 'collision')
            self.api.set_joints(self.robots[robot], arm['joints_rad'])
        ur = state['robots']['UR5e']
        held = ur['holding']
        positions = (self.tasks[held]['waypoints']['grasp']['tool_state_after'].get('finger_positions_m', self.api.UR_CFG.gripper_open_positions)
            if ur['tool_closed'] and held else self.api.UR_CFG.gripper_open_positions)
        for index, value in zip(self.api.UR_CFG.gripper_joint_indices, positions):
            p.resetJointState(self.robots['UR5e']['body'], index, value, targetVelocity=0)
        for pid, part in state['parts'].items():
            if part['phase'] == 'carried':
                arm = self.robots[part['holder']]
                transform = link_transform(arm['body'], arm['tcp_link_index']) @ np.asarray(part['attachment'])
                part['world_transform'] = transform.tolist()
            self.api.set_pose(self.loaded['object_ids'][pid], np.asarray(part['world_transform']))
        p.performCollisionDetection()
        return state

    def _task_context(self, state, robot, task):
        task = self.tasks[task] if task else self.representative[robot]
        part = state['parts'][task['part']]
        held = state['robots'][robot]['holding'] == task['part']
        installed = [pid for pid, row in state['parts'].items() if row['phase'] == 'released']
        return task, {'installed_parts': installed, 'part_world_transform': part['world_transform'],
            'holding_part': held, 'allow_tool_part_contact': held,
            'is_source': part['phase'] == 'source', 'part_at_nominal_goal': part['phase'] == 'released',
            'tool_state': {'vacuum': 'on' if state['robots'][robot]['tool_closed'] else 'off'} if robot == 'Fanuc' else
                {'finger_positions_m': list(self.api.UR_CFG.gripper_open_positions) if not held else
                    self.tasks[task['part']]['waypoints']['grasp']['tool_state_after'].get('finger_positions_m', self.api.UR_CFG.gripper_open_positions)}}

    def check(self, state, robot, task, phase, contact=False):
        from thesis.benchmarks.case2_grasp_interfaces import link_transform
        state = self.apply(copy.deepcopy(state))
        physical, context = self._task_context(state, robot, task)
        context['allow_tool_part_contact'] = context['holding_part'] or contact
        # Despite its historic name, this routine queries the ACTUAL passive
        # joints; unlike TaskScene it performs no HOME assertion or cached proof.
        waiting = self.api.passive_home_collision_check(self.loaded, self.robots, physical)
        waiting['scope'] = 'actual_persistent_wait_pose_checked_this_sample'
        other = 'Fanuc' if robot == 'UR5e' else 'UR5e'
        waiting['joints_rad'] = [p.getJointState(self.robots[other]['body'], i)[0] for i in self.robots[other]['arm_joint_indices']]
        if waiting['joints_rad'] != state['robots'][other]['joints_rad']:
            raise CycleStop('waiting_robot_readback_mismatch', 'incomplete')
        context['other_robot_HOME_collision'] = waiting
        collision = self.api.collision_check(self.scene, self.loaded, self.robots, physical, context)
        active = self.robots[robot]
        snapshot = {'joints_rad': list(state['robots'][robot]['joints_rad']),
            'TCP_world': link_transform(active['body'], active['tcp_link_index']).tolist(),
            'piece_state': context, 'within_limits': True, 'collision_free': collision['collision_free'], 'collisions': collision}
        if (task == 'P1' and robot == 'Fanuc' and state['parts']['P1']['phase'] == 'carried'
            and state['robots'][robot]['stage'] == 'pre_place' and phase in ('motion', 'PLACE_gate')
            and any(self.p1_cad_module.P1P0PlacementFallback.target(i) for i in collision['part_environment']['unexpected'])):
            snapshot = self._resolve_p1_cad(snapshot, state)
        if task == 'P3' and state['parts']['P3']['phase'] == 'carried':
            self._ensure_p3_cad()
            snapshot = self.p3_fallback.apply_installed(snapshot, 'P3', 'carried', state['parts']['P3']['attachment'],
                self.goals, context['installed_parts'])
            if self.p3_cad_stop is not None: raise self.p3_cad_stop
        if task == 'P3' and phase == 'release':
            self._ensure_p3_cad()
            independent_failure = not snapshot['within_limits'] or (not snapshot['collision_free'] and not snapshot['collisions']['unexpected'])
            audits = {}
            for pid in self.release.NAMED_PAIRS:
                if pid not in context['installed_parts']: continue
                audit = self.p3_cad.verify_pair(pid, np.asarray(state['parts']['P3']['world_transform']), np.asarray(self.goals[pid]))
                decision = self.release.cad_decision(audit)
                audits[pid] = {'decision': decision, 'CAD': audit,
                    'P3_world_m': state['parts']['P3']['world_transform'], 'predecessor_world_m': self.goals[pid]}
                if decision != 'clear':
                    snapshot['collisions']['unexpected'].append({'pair': ['P3', pid],
                        'classification': 'CAD_volumetric_collision' if decision == 'collision' else 'unresolved_goal_CAD',
                        'intersection_volume_mm3': audit.get('intersection_volume_mm3')})
            snapshot['post_release_named_CAD'] = audits
            snapshot['collision_free'] = snapshot['collisions']['collision_free'] = not independent_failure and not snapshot['collisions']['unexpected']
        # Only the existing final PLACE gate defers own-part seating to release.
        if phase == 'PLACE_gate':
            snapshot = self.release.robot_gate(snapshot, type('Gate', (), {'task': physical, 'api': self.api})())
        if robot == 'Fanuc' and task == 'P1' and phase == 'grasp':
            raw = self._lip_probe(state)
            geometry = self.lip.contact_geometry(raw, self.tool, self.records['P1']['natural_flat_region_local_mm'], self.proxy)
            if geometry['qualified']: self.nominal_lip_contact = raw
        if robot == 'Fanuc' and task == 'P1' and phase in ('release', 'initial_retreat'):
            part = state['parts']['P1']
            if part.get('release_contact_active'):
                rule = self.lip.ReleaseLipRule(self.tool, self.records['P1']['natural_flat_region_local_mm'], self.proxy)
                rule.active = part['release_contact_active']
                rule.previous_height = part.get('release_contact_height')
                snapshot = rule.apply(snapshot, self._lip_probe(state), phase=phase, sample_index=0)
                part['release_contact_active'] = rule.active
                part['release_contact_height'] = rule.previous_height
                snapshot['release_contact_events'] = rule.events
        # Assert all installed/released body poses AND both actual joint vectors.
        readbacks = {}
        for label in ROBOTS:
            values = [p.getJointState(self.robots[label]['body'], i)[0] for i in self.robots[label]['arm_joint_indices']]
            if values != state['robots'][label]['joints_rad']:
                raise CycleStop('robot_readback_mismatch:'+label, 'incomplete')
            readbacks[label] = values
        part_readbacks = {}
        for pid, part in state['parts'].items():
            if part['phase'] == 'released' and part['world_transform'] != self.goals[pid]:
                raise CycleStop('released_part_goal_changed:'+pid, 'incomplete')
            position, quaternion = p.getBasePositionAndOrientation(self.loaded['object_ids'][pid])
            measured = np.eye(4)
            measured[:3, 3] = position
            measured[:3, :3] = np.asarray(p.getMatrixFromQuaternion(quaternion)).reshape(3, 3)
            error = self.api.pose_error(measured, part['world_transform'])
            if error['position_error_m'] > self.proxy['penetration_tolerance_m'] or error['orientation_error_rad'] > self.api.SEARCH['mapping_fk_orientation_tolerance_rad']:
                raise CycleStop('part_readback_mismatch:'+pid, 'incomplete')
            part_readbacks[pid] = {'position_m': list(position), 'quaternion_xyzw': list(quaternion), 'residual': error}
        hits = measured_issues(snapshot)
        status = 'pass' if snapshot['collision_free'] else 'collision' if hits else 'geometry_unresolved'
        return {'status': status, 'state': state, 'snapshot': snapshot, 'robot_readbacks': readbacks,
                'waiting_robot': waiting, 'part_readbacks': part_readbacks, 'phase': phase}

    def _resolve_p1_cad(self, snapshot, state):
        if self.p1_cad is None:
            residual = self.ledger.residual()
            worker = self.p1_cad_module.P1P0Worker(deadline=time.perf_counter()+residual['max_wall_time_s'],
                max_verifications=self.ledger.candidate.max_cad_verifications)
            self.cad_workers.append(worker)
            original = worker.verify_pair
            self.cad_stop = None
            def charged(pid, moving, obstacle):
                try:
                    self.ledger.charge('cad_verifications')
                    worker.deadline = time.perf_counter()+self.ledger.residual()['max_wall_time_s']
                    return original(pid, moving, obstacle)
                except CycleStop as exc:
                    self.cad_stop = exc
                    raise
            worker.verify_pair = charged
            self.p1_cad = self.p1_cad_module.P1P0PlacementFallback(worker)
        out = self.p1_cad.apply(snapshot, edge=('pre_place', 'place'), part='P1', phase='carried',
            attachment=state['parts']['P1']['attachment'], p0_world=self.goals['P0'])
        if self.cad_stop is not None: raise self.cad_stop
        return out

    def _ensure_p3_cad(self):
        if self.p3_cad is not None: return
        worker = self.p3_cad_module.CADWorker()
        self.cad_workers.append(worker)
        original = worker.verify_pair
        self.p3_cad_stop = None
        def charged(pid, moving, obstacle):
            try:
                self.ledger.charge('cad_verifications')
                remaining = self.ledger.residual()['max_wall_time_s']
                outcome = []
                def query():
                    try: outcome.append(original(pid, moving, obstacle))
                    except Exception as exc: outcome.append(exc)
                thread = threading.Thread(target=query, daemon=True)
                thread.start(); thread.join(remaining)
                if thread.is_alive():
                    if worker.process is not None: worker.process.kill()
                    thread.join(1.)
                    raise CycleStop('CAD_wall_budget')
                if isinstance(outcome[0], Exception): raise outcome[0]
                return outcome[0]
            except CycleStop as exc:
                self.p3_cad_stop = exc
                raise
        worker.verify_pair = charged
        self.p3_cad = self.release.NamedCADCache(worker)
        self.p3_fallback = self.p3_cad_module.P3AssemblyFallback(self.p3_cad)

    def _lip_probe(self, state):
        from thesis.benchmarks.case2_grasp_interfaces import link_transform
        arm = self.robots['Fanuc']
        points = p.getClosestPoints(arm['body'], self.loaded['object_ids']['P1'], .01,
            linkIndexA=arm['links']['vacuum_lip'], linkIndexB=-1)
        return {'links': ['vacuum_lip', 'P1'], 'TCP_world': link_transform(arm['body'], arm['tcp_link_index']).tolist(),
            'part_world': state['parts']['P1']['world_transform'],
            'existing_mapping_angle_tolerance_rad': self.api.SEARCH['mapping_fk_orientation_tolerance_rad'],
            'points': [{'distance_m': c[8], 'point_a_world_m': list(c[5]), 'point_b_world_m': list(c[6]),
                        'normal_on_B_world': list(c[7]), 'link_indices': [c[3], c[4]]} for c in points]}

    def candidates(self, state, robot, task, stage, ledger):
        from thesis.benchmarks.case2_sampled_joint_path import nearest_representation
        target = np.asarray(self.tasks[task]['waypoints'][stage]['world_transform'])
        trials = iter(self.api.candidate_solutions(robot, self.robots[robot], target,
            self.api.base_transform(LAYOUT_KEY, robot), self.limits[robot]))
        options = []
        try:
            for index in range(ledger.task.max_trials_per_endpoint):
                ledger.charge('ik_trials')
                try: row = next(trials)
                except StopIteration: break
                q = nearest_representation(row['joints'], state['robots'][robot]['joints_rad'], self.limits[robot])
                if q is None: continue
                self.api.set_joints(self.robots[robot], q)
                from thesis.benchmarks.case2_grasp_interfaces import link_transform
                residual = self.api.pose_error(link_transform(self.robots[robot]['body'], self.robots[robot]['tcp_link_index']), target)
                if self.api.fk_valid(residual):
                    options.append({'id': index, 'joints_rad': list(q), 'FK_residual': residual, 'seed': row.get('seed_index')})
        finally:
            self.apply(copy.deepcopy(state))
        options.sort(key=lambda c: (sum(abs(a-b) for a, b in zip(c['joints_rad'], state['robots'][robot]['joints_rad'])), c['id']))
        return options

    def tool_event(self, state, task, robot, event):
        from thesis.benchmarks.case2_grasp_interfaces import link_transform
        state = self.apply(copy.deepcopy(state))
        arm, part = state['robots'][robot], state['parts'][task]
        if event == 'grasp':
            if part['phase'] != 'source' or arm['holding'] is not None:
                raise CycleStop('invalid_grasp_state', 'incomplete')
            tcp = link_transform(self.robots[robot]['body'], self.robots[robot]['tcp_link_index'])
            part.update(phase='carried', holder=robot, attachment=(np.linalg.inv(tcp) @ np.asarray(part['world_transform'])).tolist())
            arm.update(holding=task, tool_closed=True)
        else:
            if arm['holding'] != task or part['phase'] != 'carried':
                raise CycleStop('invalid_release_state', 'incomplete')
            part['pre_release_transported_world'] = copy.deepcopy(part['world_transform'])
            part.update(phase='released', holder=None, attachment=None, world_transform=copy.deepcopy(self.goals[task]))
            arm.update(holding=None, tool_closed=False)
            if task == 'P1' and robot == 'Fanuc' and self.nominal_lip_contact:
                current = self._lip_probe(self.apply(copy.deepcopy(state)))
                nominal = np.linalg.inv(self.nominal_lip_contact['part_world']) @ np.asarray(self.nominal_lip_contact['TCP_world'])
                released = np.linalg.inv(current['part_world']) @ np.asarray(current['TCP_world'])
                error = self.api.pose_error(nominal, released)
                geometry = self.lip.contact_geometry(current, self.tool, self.records['P1']['natural_flat_region_local_mm'], self.proxy)
                part['release_contact_active'] = bool(geometry['qualified'] and error['position_error_m'] <= self.proxy['penetration_tolerance_m']
                    and error['orientation_error_rad'] <= self.api.SEARCH['mapping_fk_orientation_tolerance_rad'])
        return state

    def plan(self, state, robot, task, stage, target, ledger, *, seed, direct_only=False):
        from thesis.benchmarks.case2_joint_detour import DetourBudget, search_joint_detour
        from thesis.benchmarks.case2_sampled_joint_path import sample_intervals, compact_sample
        session = self
        phase = 'initial_retreat' if state['robots'][robot]['stage'] == 'place' else 'motion'
        class World:
            limits = session.limits[robot]
            current = copy.deepcopy(state)
            def check(self, q, _phase, contact, attachment=None, closed=False):
                ledger.charge('samples')
                trial = copy.deepcopy(self.current)
                trial['robots'][robot]['joints_rad'] = list(q)
                row = session.check(trial, robot, task, self.query_phase, contact)
                self.current = row['state']
                ledger.guard()
                return row['snapshot']
        def linear(world, a, b, attachment, step):
            ledger.charge('segments')
            world.current = copy.deepcopy(state)
            n = sample_intervals(a['joint_solution'], b['joint_solution'], step)
            samples = []
            for i in range(n+1):
                alpha = i/n
                q = [(1-alpha)*x+alpha*y for x, y in zip(a['joint_solution'], b['joint_solution'])]
                final = b['name'] == stage and i == n
                world.query_phase = 'PLACE_gate' if final and stage == 'place' else phase
                # CheckedWorld delegates this custom phase without changing permissions.
                # Keep the metadata on the underlying World, not the detour proxy.
                base.query_phase = world.query_phase
                snap = world.check(q, 'cycle_v2', final and stage == 'grasp')
                snap.update(alpha=alpha, sample_index=i)
                samples.append(compact_sample(snap))
                if not snap['collision_free']: break
            ok = len(samples) == n+1 and samples[-1]['collision_free']
            return {'from': a['name'], 'to': b['name'], 'from_candidate': a, 'to_candidate': b,
                'segment_ok': ok, 'samples': samples, 'interval_count': n,
                'max_joint_step_rad': max(abs(x-y) for x, y in zip(a['joint_solution'], b['joint_solution']))/n,
                'first_failed_sample': None if ok else samples[-1]}
        base = World()
        # Fresh state for each branch, not a reset of either robot to HOME.
        original_linear = linear
        def validate(w, a, b, attachment, step):
            base.current = copy.deepcopy(state)
            return original_linear(w, a, b, attachment, step)
        residual = ledger.residual()
        if residual['max_samples'] <= 0: raise CycleStop('max_samples')
        start = {'name': 'cycle_edge_start', 'joint_solution': list(state['robots'][robot]['joints_rad'])}
        end = {'name': stage, 'joint_solution': list(target)}
        budget = DetourBudget(seed=seed,
            max_nodes=1 if direct_only or getattr(ledger, 'detour_direct_only', False) else getattr(ledger, 'detour_max_nodes', 64),
            max_proposals=max(1, getattr(ledger, 'detour_max_proposals', 256)),
            max_collision_checks=residual['max_samples'], max_wall_time_s=residual['max_wall_time_s'])
        try:
            search = search_joint_detour(base, start, end, budget=budget, edge_validator=validate, stop_exceptions=(CycleStop,))
        finally:
            self.apply(copy.deepcopy(state))
        return {'status': search['status'], 'reason': search['reason'], 'evidence': search,
                'legs': [search['attempted_edges'][i] for i in search['selected_edge_indices']]}
