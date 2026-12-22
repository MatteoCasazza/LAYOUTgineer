"""Fixed-waypoint sampled joint chains for Case 2 P1/P3; no motion planner."""
import copy
import math
from types import SimpleNamespace

import numpy as np
import pybullet as p

from thesis.evaluator.waypoint_motion_validator import WaypointMotionValidator as Case1
from thesis.benchmarks.case2_grasp_interfaces import link_transform

FOUND = 'sampled_joint_path_found'
ENDPOINTS = 'endpoints_only'
NOT_FOUND = 'no_sampled_joint_path_found'
CHAIN = ('HOME_start', 'pre_grasp', 'grasp', 'retreat_pick', 'pre_place', 'place', 'retreat_place', 'HOME_end')
MAX_JOINT_STEP_RAD = .025
MIN_INTERVALS = 10

# Reuse the pure Case 1 representation selection without constructing its evaluator.
PURE = SimpleNamespace(joint_motion_l1=lambda a, b: Case1.joint_motion_l1(None, a, b))


def nearest_representation(q, reference, limits):
    return Case1.closest_equivalent_configuration(PURE, q, reference, limits)


def sample_intervals(start, end, max_step=MAX_JOINT_STEP_RAD):
    if not math.isfinite(max_step) or max_step <= 0:
        raise ValueError('Positive finite sampling step required')
    return max(MIN_INTERVALS, math.ceil(float(np.max(np.abs(np.array(end) - start))) / max_step))


def segment_phase(start):
    return 'carried' if start in ('grasp', 'retreat_pick', 'pre_place') else 'released' if start in ('place', 'retreat_place') else 'source'


def inventory_phase(endpoint):
    return 'carried' if endpoint in ('retreat_pick', 'pre_place') else 'released' if endpoint in ('place', 'retreat_place', 'HOME_end') else 'source'


class TaskScene:
    def __init__(self, api, scene, loaded, robots, task, records):
        self.api, self.scene, self.loaded, self.robots, self.task = api, scene, loaded, robots, task
        self.active = robots[task['robot']]
        self.installed = api.required_installed_parts(records, task['part'])
        self.source = np.array(task['source_part_world_transform'])
        self.goal = np.array(task['goal_part_world_transform'])
        self.nominal_attachment = np.linalg.inv(task['grasp_transform_part_tcp'])
        self.limits = api.joint_limits(self.active)
        self.other_label = 'Fanuc' if task['robot'] == 'UR5e' else 'UR5e'
        self.other_static_report = None

    def reset(self, phase):
        for obj in self.scene['physical_objects']:
            name = obj['name']
            transform = self.scene['goal_transforms'][name] if name in self.installed else obj['world_transform']
            if name == self.task['part']:
                transform = self.goal if phase == 'released' else self.source
            self.api.set_pose(self.loaded['object_ids'][name], transform)
        for state in self.robots.values():
            self.api.set_joints(state, state['home_joints_rad'])
        self.tool(False)

    def tool(self, closed):
        positions = self.task['waypoints']['grasp']['tool_state_after'].get('finger_positions_m', self.api.UR_CFG.gripper_open_positions) if self.task['robot'] == 'UR5e' and closed else self.api.UR_CFG.gripper_open_positions
        for index, value in zip(self.api.UR_CFG.gripper_joint_indices, positions):
            p.resetJointState(self.robots['UR5e']['body'], index, value, targetVelocity=0)
        return {'finger_positions_m': list(positions)} if self.task['robot'] == 'UR5e' else {'vacuum': 'on' if closed else 'off'}

    def check(self, joints, phase, allow_contact, attachment=None, closed=False):
        self.api.set_joints(self.active, joints)
        tool_state = self.tool(closed)
        tcp = link_transform(self.active['body'], self.active['tcp_link_index'])
        part = tcp @ attachment if phase == 'carried' else self.goal if phase == 'released' else self.source
        self.api.set_pose(self.loaded['object_ids'][self.task['part']], part)
        other = self.robots[self.other_label]
        other_q = [p.getJointState(other['body'], index)[0] for index in other['arm_joint_indices']]
        if other_q != other['home_joints_rad']:
            raise RuntimeError('Passive robot moved from HOME')
        context = {'installed_parts': self.installed, 'part_world_transform': part.tolist(),
                   'holding_part': phase == 'carried', 'allow_tool_part_contact': allow_contact,
                   'is_source': phase == 'source', 'part_at_nominal_goal': phase == 'released',
                   'other_robot_HOME': {'robot': self.other_label, 'joint_positions_rad': other_q}, 'tool_state': tool_state}
        p.performCollisionDetection()
        if self.other_static_report is None:
            static = self.api.passive_home_collision_check(self.loaded, self.robots, self.task)
            self.other_static_report = {**static,
                'unexpected': [item for item in static['unexpected'] if item.get('object') != self.task['part']],
                'contacts': [item for item in static.get('contacts', []) if item.get('object') != self.task['part']],
                'reuse_policy': 'Passive HOME self/static environment fixed by reset; own moving piece is queried by part_environment on every sample'}
        context['other_robot_HOME_collision'] = self.other_static_report
        collision = self.api.collision_check(self.scene, self.loaded, self.robots, self.task, context)
        limits_ok = self.api.in_limits(joints, self.limits)
        if not limits_ok:
            collision['unexpected'].append({'category': 'joint_limits', 'joints_rad': list(joints)})
            collision['collision_free'] = False
        return {'joints_rad': list(joints), 'TCP_world': tcp.tolist(), 'piece_state': context,
                'within_limits': limits_ok, 'collision_free': collision['collision_free'], 'collisions': collision}


def endpoint_inventory(world):
    api = world.api
    inventory = []
    layers = {}
    base = api.base_transform('opposite_ur5e_shift20mm_candidate', world.task['robot'])
    for endpoint in CHAIN[1:-1]:
        phase = inventory_phase(endpoint)
        world.reset(phase)
        target = np.array(world.task['waypoints'][endpoint]['world_transform'])
        row = {'endpoint': endpoint, 'target_TCP_world': target.tolist(), 'installed_parts': world.installed,
               'attempts': [], 'candidate_count': 0}
        free = []
        # Exhaust all existing deterministic Fanuc seeds; endpoint API's stop-on-first-free is not used here.
        for trial in api.candidate_solutions(world.task['robot'], world.active, target, base, world.limits):
            q = trial['joints']
            allow = endpoint in ('grasp', 'retreat_pick', 'pre_place', 'place')
            snapshot = world.check(q, phase, allow, world.nominal_attachment, closed=allow)
            residual = api.pose_error(snapshot['TCP_world'], target)
            trial = {**trial, 'FK_residual': residual, 'FK_accepted': api.fk_valid(residual), 'snapshot': snapshot}
            trial['accepted'] = trial['within_limits'] and trial['FK_accepted'] and snapshot['collision_free']
            if trial['accepted']:
                # Keep all numerical candidates: do not merge approximate roots or arbitrary 2pi coordinates.
                free.append({'name': endpoint, 'id': len(free), 'joint_solution': list(q),
                             'branch_index': trial.get('branch'), 'seed_index': trial.get('seed_index'),
                             'FK_residual': residual})
            row['attempts'].append(trial)
        layers[endpoint] = free
        row['candidate_count'] = len(free)
        row['status'] = 'collision_free_endpoint_found' if free else 'no_collision_free_endpoint_found'
        inventory.append(row)
    return inventory, layers


class SegmentAdapter:
    """Bridge the unchanged Case 1 sampler to Case 2's link-level collision rules."""
    def __init__(self, world, start, end, attachment, intervals):
        self.world, self.start, self.end = world, start, end
        self.phase = segment_phase(start['name'])
        self.attachment, self.intervals = attachment, intervals
        self.step = 0
        self.samples = []
        self.q = start['joint_solution']

    def set_arm_joints(self, robot_id, joint_values):
        self.q = joint_values
        self.step += 1

    def apply_gripper_state(self, robot_id, gripper):
        pass  # TaskScene.check applies the FROM tool state exactly once per sample.

    def update_carried_object_pose(self, robot_id, carried_object_state):
        pass  # TaskScene.check reconstructs the part from the actual TCP before all collision queries.

    def check_collision(self, *args, **kwargs):
        closed = self.phase == 'carried'
        contact = closed or (self.start['name'] == 'pre_grasp' and self.step == self.intervals) or (self.start['name'] == 'place' and self.step == 0)
        snapshot = self.world.check(self.q, self.phase, contact, self.attachment, closed)
        snapshot.update(sample_index=self.step, alpha=self.step / self.intervals, object_phase=self.phase)
        self.samples.append(snapshot)
        issues = snapshot['collisions']['unexpected']
        return {'collision_free': not issues, 'collisions': [json_label(item) for item in issues], 'collision_details': issues}

    def check_carried_object_collision(self, **kwargs):
        # Reuse the already queried piece/environment result; no duplicate Bullet calls.
        issues = self.samples[-1]['collisions']['part_environment']['unexpected']
        return {'collision_free': not issues, 'collisions': [json_label(item) for item in issues]}

    def combine_collision_results(self, *results):
        return Case1.combine_collision_results(None, *results)


def json_label(item):
    return str(item.get('category', item.get('classification', 'collision'))) + ':' + str(item.get('pair', item.get('links', item.get('object', 'unknown'))))


def compact_sample(snapshot):
    collision = snapshot['collisions']
    result = {key: value for key, value in snapshot.items() if key != 'collisions'}
    # Preserve piece pose, actual TCP, joints and every rejection/contact witness.
    result['collisions'] = {key: collision[key] for key in ('collision_free', 'unexpected', 'contacts', 'part_environment')}
    result['collisions']['self_unexpected_pairs'] = collision['self_collision']['unexpected_pairs']
    result['collisions']['self_contacts'] = collision['self_collision']['pairs']
    return result


def validate_edge(world, start, end, attachment, max_step=MAX_JOINT_STEP_RAD):
    phase = segment_phase(start['name'])
    world.reset(phase)
    n = sample_intervals(start['joint_solution'], end['joint_solution'], max_step)
    adapter = SegmentAdapter(world, start, end, attachment, n)
    adapter.check_collision()  # Include alpha=0, which Case 1 checks separately.
    if adapter.samples[-1]['collision_free']:
        result = Case1.validate_segment_motion(adapter, world.active['body'],
            {**start, 'gripper': 'closed' if phase == 'carried' else 'open', 'allowed_objects': []}, end,
            world.loaded['object_ids'], world.loaded['object_types'],
            carried_object_state={'object_name': world.task['part'], 'T_TCP_part': attachment} if phase == 'carried' else None, num_steps=n)
    else:
        result = {'segment_ok': False, 'failed_step': 0, 'failed_alpha': 0.}
    failure = next((sample for sample in adapter.samples if not sample['collision_free']), None)
    row = {'from': start['name'], 'to': end['name'], 'from_candidate': start, 'to_candidate': end,
           'object_phase': phase, 'T_TCP_part': attachment.tolist() if phase == 'carried' else None, 'interval_count': n, 'planned_sample_count_including_start': n + 1,
           'max_joint_step_rad': float(np.max(np.abs(np.array(end['joint_solution']) - start['joint_solution']))) / n,
           'samples': [compact_sample(sample) for sample in adapter.samples],
           'segment_ok': bool(result['segment_ok']), 'first_failed_sample': compact_sample(failure) if failure else None}
    # Closing/releasing are separate zero-motion boundary checks, not a blanket contact allowance.
    if row['segment_ok'] and end['name'] == 'grasp':
        closure = world.check(end['joint_solution'], 'source', True, closed=True)
        closure.update(sample_index=n, alpha=1., object_phase='source_closure')
        row['boundary_event'] = {'event': 'close_or_vacuum_on', 'snapshot': compact_sample(closure)}
        row['segment_ok'] = closure['collision_free']
        if not row['segment_ok']:
            row['first_failed_sample'] = compact_sample(closure)
    if row['segment_ok'] and end['name'] == 'place':
        release = world.check(end['joint_solution'], 'released', True, closed=False)
        release.update(sample_index=n, alpha=1., object_phase='released_boundary')
        row['boundary_event'] = {'event': 'deterministic_manifest_release', 'snapshot': compact_sample(release)}
        row['release_closure_residual'] = world.api.pose_error(adapter.samples[-1]['piece_state']['part_world_transform'], world.goal)
        row['segment_ok'] = release['collision_free'] and world.api.fk_valid(row['release_closure_residual'])
        if not row['segment_ok']:
            row['first_failed_sample'] = compact_sample(release)
            row['boundary_failure_reason'] = 'release_collision_or_rigid_attachment_goal_residual'
    return row


def search_task(world, max_step=MAX_JOINT_STEP_RAD, endpoints_only=False):
    inventory, layers = endpoint_inventory(world)
    home = list(world.active['home_joints_rad'])
    result = {'part': world.task['part'], 'robot': world.task['robot'], 'chain': list(CHAIN),
              'installed_predecessors_at_all_samples': world.installed, 'endpoint_inventory': inventory,
              'endpoints_passed': all(layers[name] for name in CHAIN[1:-1]), 'explored_edges': [],
              'selected_configurations': [], 'selected_edge_indices': [], 'first_failure': None,
              'longest_valid_prefix': [], 'longest_valid_prefix_edge_indices': []}
    if endpoints_only:
        result['status'] = ENDPOINTS
        return result
    if not result['endpoints_passed']:
        result['status'] = NOT_FOUND
        result['reason'] = 'At least one endpoint lacks an accepted candidate in the required predecessor state'
        return result
    start = {'name': 'HOME_start', 'id': 0, 'joint_solution': home, 'branch_index': None}
    cache = {}
    dead_states = set()
    def visit(index, previous, attachment, path, selected_edges):
        if len(path) > len(result['longest_valid_prefix']):
            result['longest_valid_prefix'] = path
            result['longest_valid_prefix_edge_indices'] = selected_edges
        if index == len(CHAIN):
            return path, selected_edges
        state_key = (index, tuple(previous['joint_solution']), None if attachment is None else tuple(attachment.ravel()))
        if state_key in dead_states:
            return None
        name = CHAIN[index]
        choices = [{'name': 'HOME_end', 'id': 0, 'joint_solution': home, 'branch_index': None}] if name == 'HOME_end' else layers[name]
        options = []
        for candidate in choices:
            q = home if name == 'HOME_end' else nearest_representation(candidate['joint_solution'], previous['joint_solution'], world.limits)
            if q is not None:
                options.append({**candidate, 'joint_solution': list(q)})
        options.sort(key=lambda candidate: (PURE.joint_motion_l1(previous['joint_solution'], candidate['joint_solution']), candidate['id']))
        for candidate in options:
            key = (index, tuple(previous['joint_solution']), tuple(candidate['joint_solution']), None if attachment is None else tuple(attachment.ravel()))
            if key not in cache:
                edge = validate_edge(world, previous, candidate, attachment, max_step)
                edge_index = len(result['explored_edges'])
                result['explored_edges'].append(edge)
                if edge_index % 16 == 0:
                    print('EDGE', world.task['part'], edge_index, previous['name'], '->', candidate['name'], 'PASS' if edge['segment_ok'] else 'FAIL', flush=True)
                cache[key] = edge_index
            edge_index = cache[key]
            edge = result['explored_edges'][edge_index]
            if not edge['segment_ok']:
                if result['first_failure'] is None:
                    result['first_failure'] = {'segment': [previous['name'], candidate['name']], 'edge_index': edge_index,
                                               'sample': edge['first_failed_sample'], 'reason': edge.get('boundary_failure_reason')}
                continue
            next_attachment = attachment
            if name == 'grasp':
                # Capture actual TCP-to-piece at closure and retain it for the whole carried chain.
                tcp = np.array(edge['boundary_event']['snapshot']['TCP_world'])
                next_attachment = np.linalg.inv(tcp) @ world.source
            found = visit(index + 1, candidate, next_attachment, path + [candidate], selected_edges + [edge_index])
            if found:
                return found
        dead_states.add(state_key)
        return None
    found = visit(1, start, None, [start], [])
    result['status'] = FOUND if found else NOT_FOUND
    if found:
        result['selected_configurations'], result['selected_edge_indices'] = found
    frontier = result['longest_valid_prefix'][-1]['name']
    result['blocking_frontier_failures'] = [i for i, edge in enumerate(result['explored_edges']) if edge['from'] == frontier and not edge['segment_ok']]
    result['segment_coverage'] = [{'from': left, 'to': right,
        'checked_edge_count': sum(edge['from'] == left and edge['to'] == right for edge in result['explored_edges']),
        'passing_edge_count': sum(edge['from'] == left and edge['to'] == right and edge['segment_ok'] for edge in result['explored_edges'])}
        for left, right in zip(CHAIN, CHAIN[1:])]
    result['finite_search_exhausted'] = not bool(found)
    result['reason'] = 'Complete fixed-waypoint chain with checked samples' if found else 'No chain among the enumerated endpoint candidates with nearest in-limit representations and sampled linear joint edges'
    return result
