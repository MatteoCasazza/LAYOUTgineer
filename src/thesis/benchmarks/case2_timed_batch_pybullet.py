"""Simultaneous Case 2 DIRECT snapshots; existing link-level collision authority.

No passive-HOME collision cache: both complete robot queries run at every
instant, against actual dynamic piece poses. Unresolved concave/seating checks
remain unresolved; this backend does not grant a new CAD seating exemption.
"""
import copy
from contextlib import contextmanager
import json
from types import SimpleNamespace


def _finite_witness(issue):
    distance = issue.get('distance_m', issue.get('minimum_distance_m'))
    if distance is None:
        distance = issue.get('measured_contact', {}).get('minimum_distance_m')
    return {**copy.deepcopy(issue), 'distance_m': distance}


class Case2SimultaneousScene:
    def __init__(self, api, scene, loaded, robots, tasks, installed, release, idle_robots=(), part_fallback=None, goal_cad=None):
        self.api, self.scene, self.loaded, self.robots = api, copy.deepcopy(scene), loaded, robots
        self.tasks = {task['part']: task for task in tasks}
        self.installed = list(installed)
        self.release = release
        self.idle_robots = list(idle_robots)
        self.part_fallback, self.goal_cad = part_fallback, goal_cad
        self.parts = {}
        self.tool_states = {}
        self.last_states = None
        for obj in self.scene['physical_objects']:
            if obj['name'] in installed:
                obj['world_transform'] = scene['goal_transforms'][obj['name']]
            api.set_pose(loaded['object_ids'][obj['name']], obj['world_transform'])

    def home(self, robot):
        return list(self.robots[robot]['home_joints_rad'])

    def apply(self, states):
        import numpy as np
        import pybullet as p
        from thesis.benchmarks.case2_grasp_interfaces import link_transform
        # Set BOTH arms before either TCP/part reconstruction or any query.
        for label in self.idle_robots:
            self.api.set_joints(self.robots[label], self.home(label))
        for state in states.values():
            robot = self.robots[state['robot']]
            if not self.api.in_limits(state['joints'], self.api.joint_limits(robot)):
                raise ValueError('joint_limits:' + state['task_id'])
            self.api.set_joints(robot, state['joints'])
        for pid, state in states.items():
            task = self.tasks[pid]
            if state['robot'] == 'UR5e':
                positions = (task['waypoints']['grasp']['tool_state_after'].get('finger_positions_m', self.api.UR_CFG.gripper_open_positions)
                             if state['closed'] else self.api.UR_CFG.gripper_open_positions)
                for index, value in zip(self.api.UR_CFG.gripper_joint_indices, positions):
                    p.resetJointState(self.robots['UR5e']['body'], index, value, targetVelocity=0)
                self.tool_states[pid] = {'finger_positions_m': list(positions)}
            else:
                self.tool_states[pid] = {'vacuum': 'on' if state['closed'] else 'off'}
            tcp = link_transform(self.robots[state['robot']]['body'], self.robots[state['robot']]['tcp_link_index'])
            part = (tcp @ np.asarray(state['attachment']) if state['phase'] == 'carried' else
                    np.asarray(task['goal_part_world_transform'] if state['phase'] == 'released' else task['source_part_world_transform']))
            self.parts[pid] = part.tolist()
            self.api.set_pose(self.loaded['object_ids'][pid], part)
            next(obj for obj in self.scene['physical_objects'] if obj['name'] == pid)['world_transform'] = part.tolist()
        self.last_states = copy.deepcopy(states)
        p.performCollisionDetection()

    def grasp_attachment(self, pid):
        import numpy as np
        from thesis.benchmarks.case2_grasp_interfaces import link_transform
        robot = self.robots[self.tasks[pid]['robot']]
        return (np.linalg.inv(link_transform(robot['body'], robot['tcp_link_index'])) @ np.asarray(self.parts[pid])).tolist()

    def check(self, states, *, releasing, grasping):
        import pybullet as p
        from thesis.benchmarks.case2_grasp_interfaces import link_transform
        from thesis.benchmarks.case2_pybullet_batch_validator import measured_issues
        reports, witnesses, unresolved = {}, [], []
        installed = self.installed + [pid for pid, state in states.items() if state['phase'] == 'released']
        for pid, state in states.items():
            task, robot = self.tasks[pid], self.robots[state['robot']]
            tcp = link_transform(robot['body'], robot['tcp_link_index']).tolist()
            context = {'installed_parts': installed, 'part_world_transform': self.parts[pid],
                'holding_part': state['phase'] == 'carried', 'allow_tool_part_contact': state['closed'] or pid in grasping,
                'is_source': state['phase'] == 'source', 'part_at_nominal_goal': state['phase'] == 'released',
                'tool_state': self.tool_states[pid]}
            collision = self.api.collision_check(self.scene, self.loaded, self.robots, task, context)
            cleared_goal_pairs = set()
            if self.goal_cad is not None and pid == 'P3' and state['phase'] == 'released':
                for obstacle in ('P0', 'P1', 'P2'):
                    if obstacle not in self.installed:
                        continue
                    import numpy as np
                    audit = self.goal_cad.verify_pair(obstacle, np.asarray(self.parts[pid]), np.asarray(self.scene['goal_transforms'][obstacle]))
                    decision = self.release.cad_decision(audit)
                    if decision == 'clear':
                        cleared_goal_pairs.add((pid, obstacle))
                    else:
                        collision['unexpected'].append({'pair': [pid, obstacle],
                            'classification': 'CAD_volumetric_collision' if decision == 'collision' else 'unresolved_goal_CAD',
                            'intersection_volume_mm3': audit.get('intersection_volume_mm3')})
            # Default remains conservative; only explicit exact-pose CAD may resolve a reference.
            for note in collision['part_environment'].get('CAD_reference_contacts', []):
                if tuple(note['pair']) not in cleared_goal_pairs:
                    collision['unexpected'].append({**note, 'classification': 'unresolved_nominal_seating_requires_CAD'})
            if cleared_goal_pairs:
                for field in (collision['unexpected'], collision['part_environment']['unexpected']):
                    field[:] = [i for i in field if not (tuple(i.get('pair', [])) in cleared_goal_pairs
                        and i.get('classification') == 'unresolved_concave_part_environment')]
            snapshot = {'within_limits': True, 'collision_free': not collision['unexpected'],
                'TCP_world': tcp, 'joints_rad': list(state['joints']), 'piece_state': context, 'collisions': collision}
            collision['collision_free'] = snapshot['collision_free']
            if self.part_fallback is not None:
                snapshot = self.part_fallback.apply_installed(snapshot, pid, state['phase'], state['attachment'],
                                                               self.scene['goal_transforms'], self.installed)
            if pid in releasing:
                snapshot = self.release.robot_gate(snapshot, SimpleNamespace(task=task, api=self.api))
            if pid in grasping:
                residual = self.api.pose_error(tcp, task['waypoints']['grasp']['world_transform'])
                if not self.api.fk_valid(residual):
                    snapshot['collisions']['unexpected'].append({'category': 'grasp_FK', 'residual': residual})
            actual_q = [p.getJointState(robot['body'], index)[0] for index in robot['arm_joint_indices']]
            if actual_q != state['joints']:
                raise ValueError('actual_joint_readback_mismatch:' + pid)
            if state['completed'] and state['phase'] == 'released':
                if actual_q != self.home(state['robot']) or state['closed']:
                    raise ValueError('completed_robot_not_HOME_open_empty:' + pid)
                if state['robot'] == 'UR5e':
                    fingers = [p.getJointState(robot['body'], i)[0] for i in self.api.UR_CFG.gripper_joint_indices]
                    if fingers != list(self.api.UR_CFG.gripper_open_positions):
                        raise ValueError('waiting_HandE_not_open')
            hits = measured_issues(snapshot)
            witnesses.extend({**_finite_witness(hit), 'query_robot': state['robot']} for hit in hits)
            unresolved.extend({**copy.deepcopy(issue), 'query_robot': state['robot']}
                              for issue in snapshot['collisions']['unexpected']
                              if not any(all(hit.get(k) == v for k, v in issue.items()) for hit in hits))
            reports[pid] = {'robot': state['robot'], 'phase': state['phase'], 'waiting': state['waiting'],
                'actual_joints': actual_q, 'TCP_world': tcp, 'part_world': self.parts[pid],
                'part_pose_readback': p.getBasePositionAndOrientation(self.loaded['object_ids'][pid]),
                'tool_state': self.tool_states[pid], 'collision_query': snapshot['collisions'],
                'measured_finger_positions_m': ([p.getJointState(robot['body'], i)[0] for i in self.api.UR_CFG.gripper_joint_indices] if state['robot'] == 'UR5e' else None)}
        idle_reports = {}
        for label in self.idle_robots:
            robot = self.robots[label]
            actual_q = [p.getJointState(robot['body'], i)[0] for i in robot['arm_joint_indices']]
            if actual_q != self.home(label):
                raise ValueError('idle_robot_left_HOME:' + label)
            captured = {}
            original = self.api.corrected_endpoint_self_report
            def capture(state, *args):
                row = original(state, *args)
                captured.update(copy.deepcopy(row))
                return row
            self.api.corrected_endpoint_self_report = capture
            helper = self.api.home_helpers()
            original_ur = helper.ur5e_self_report
            if label == 'UR5e':
                def capture_ur(state):
                    row = original_ur(state)
                    captured.update(copy.deepcopy(row))
                    return row
                helper.ur5e_self_report = capture_ur
            try:
                report = self.api.passive_home_collision_check(self.loaded, self.robots, next(iter(self.tasks.values())))
            finally:
                self.api.corrected_endpoint_self_report = original
                helper.ur5e_self_report = original_ur
            report['self_collision'] = captured
            snapshot = {'collisions': {'unexpected': report['unexpected']},
                        'piece_state': {'other_robot_HOME_collision': report}}
            hits = measured_issues(snapshot)
            witnesses.extend({**_finite_witness(hit), 'query_robot': label} for hit in hits)
            unresolved.extend({**issue, 'query_robot': label} for issue in report['unexpected']
                              if not any(all(hit.get(k) == v for k, v in issue.items()) for hit in hits))
            idle_reports[label] = {'actual_joints': actual_q, 'at_HOME': True, 'tool_state': 'open_empty', 'collision_query': report}
        status = 'collision' if witnesses else 'geometry_unresolved' if unresolved else 'pass'
        return {'status': status, 'evidence': {'witnesses': witnesses, 'unresolved': unresolved,
            'tasks': reports, 'idle_robots': idle_reports, 'policy': 'Both full robot queries on a shared instantaneous scene; no HOME cache'}}


@contextmanager
def open_case2_timed_direct_scene(request, *, source_urdf=None, source_zip=None, part_fallback=None, goal_cad=None):
    """No IK and no planning; caller supplies all joint times and event times."""
    from contextlib import ExitStack
    from pathlib import Path
    from thesis.benchmarks.case2_pybullet_batch_validator import ROOT, LAYOUT_KEY, _private, single_task_scope
    # Validate each task descriptor with the existing cheap request gate.
    for task in request['tasks']:
        single = {**copy.deepcopy(request), 'tasks': [task], 'execution_mode': 'single',
                  'idle_robots': [r for r in ('UR5e', 'Fanuc') if r != task['robot']]}
        if not single_task_scope(single):
            raise ValueError('inconsistent_task_layout_or_inventory')
    from thesis.benchmarks import case2_endpoint_ik
    helper = _private('_timed_home', ROOT / 'scripts/case2/diagnostics/preview_case2_dual_robot_cell.py')
    api = _private('_timed_queries', case2_endpoint_ik.__file__)
    release = _private('_timed_release', ROOT / 'scripts/case2/diagnostics/case2_exact_goal_release.py')
    scene = api.build_case2_static_scene('v2')
    for name, pose in request['layout'].items():
        if not name.endswith('_base'):
            transform = scene['frames']['fixture' if name == 'assembly_fixture' else name]
            if pose != {'x': transform[0][3], 'y': transform[1][3], 'yaw': 0.}:
                raise ValueError('unsupported_non_nominal_resource_pose:' + name)
    original = helper.base_poses
    nominal = original('opposite')
    poses = tuple(((request['layout'][r+'_base']['x'], request['layout'][r+'_base']['y'], nominal[i][0][2]),
                   (0., 0., request['layout'][r+'_base']['yaw'])) for i, r in enumerate(('UR5e', 'Fanuc')))
    helper.base_poses = lambda name: poses if name == LAYOUT_KEY else original(name)
    api.home_helpers = lambda: helper
    tasks, _ = api.endpoint_tasks(scene)
    selected = []
    for task in request['tasks']:
        matches = [t for t in tasks if t['part'] == task['part'] and t['robot'] == task['robot'] and t['variant'] == task['grasp_variant']]
        if len(matches) != 1:
            raise ValueError('unsupported_task_robot_variant')
        selected.append(matches[0])
    tool_path = ROOT / json.loads((ROOT / 'assets/case2/task_frames/fanuc_lateral_candidates_v2.json').read_text())['tool_config']
    sources = helper.resolve_fanuc_inputs(source_urdf or Path.home() / 'Downloads/fanuc_crx_10ia_l.urdf',
                                          source_zip or Path.home() / 'Downloads/visual.zip')
    from thesis.benchmarks.case2_fanuc_proxy_pybullet import temporary_derivative
    from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
    with ExitStack() as stack:
        path, _ = stack.enter_context(temporary_derivative(*sources, tool_config_path=tool_path))
        client = stack.enter_context(direct_connection())
        loaded = load_case2_static_scene(scene)
        robots = helper.load_home_robots(LAYOUT_KEY, path, client)
        api.validate_mapping(LAYOUT_KEY, robots, json.loads(tool_path.read_text()))
        yield Case2SimultaneousScene(api, scene, loaded, robots, selected, request['installed_before_batch'], release,
                                     request.get('idle_robots', []), part_fallback, goal_cad)
