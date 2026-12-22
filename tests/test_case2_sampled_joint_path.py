"""Sampled-chain guards: intermediate failures, rigid carry, release and branch search."""
from types import SimpleNamespace
import copy
import numpy as np
import pytest

from thesis.benchmarks import case2_sampled_joint_path as path
from thesis.benchmarks import case2_endpoint_ik as ik


def collision():
    return {'collision_free': True, 'unexpected': [], 'contacts': [],
            'part_environment': {'unexpected': [], 'CAD_reference_contacts': []},
            'self_collision': {'unexpected_pairs': [], 'pairs': []}}


class FakeWorld:
    def __init__(self, fail_middle=False):
        self.task = {'part': 'P3', 'robot': 'UR5e'}
        self.active = {'body': 0, 'home_joints_rad': [0.]*6}
        self.limits = [(-6.28, 6.28)]*6
        self.installed = ['P0', 'P1', 'P2']
        self.loaded = {'object_ids': {}, 'object_types': {}}
        self.source = np.eye(4)
        self.goal = np.eye(4)
        self.api = ik
        self.fail_middle = fail_middle
        self.calls = []

    def reset(self, phase):
        self.calls.append(('reset', phase))

    def check(self, q, phase, allow_contact, attachment=None, closed=False):
        self.calls.append((phase, allow_contact, closed))
        tcp = np.eye(4)
        part = tcp @ attachment if phase == 'carried' else self.goal if phase == 'released' else self.source
        report = collision()
        if self.fail_middle and .4 < q[0] < .6:
            report['collision_free'] = False
            report['unexpected'] = [{'category': 'robot_environment', 'pair': ['arm', 'table']}]
        return {'joints_rad': list(q), 'TCP_world': tcp.tolist(), 'piece_state': {'part_world_transform': part.tolist()},
                'within_limits': True, 'collision_free': report['collision_free'], 'collisions': report}


def candidate(name, q=0., index=0):
    return {'name': name, 'joint_solution': [q]+[0.]*5, 'id': index, 'branch_index': index}


def test_sampler_reuses_case1_and_rejects_intermediate_collision():
    world = FakeWorld(fail_middle=True)
    edge = path.validate_edge(world, candidate('HOME_start'), candidate('pre_grasp', 1.), None)
    assert not edge['segment_ok']
    failure = edge['first_failed_sample']
    assert 0 < failure['sample_index'] < edge['interval_count']
    assert 0 < failure['alpha'] < 1
    assert edge['samples'][0]['alpha'] == 0
    assert edge['max_joint_step_rad'] <= path.MAX_JOINT_STEP_RAD
    assert failure['collisions']['unexpected'][0]['pair'] == ['arm', 'table']


def test_carried_sampler_adapts_case1_state_and_preserves_transform():
    world = FakeWorld()
    attachment = np.eye(4); attachment[0, 3] = .01
    edge = path.validate_edge(world, candidate('grasp'), candidate('retreat_pick', .3), attachment)
    assert edge['segment_ok']
    assert len(edge['samples']) == edge['interval_count'] + 1
    assert edge['T_TCP_part'] == attachment.tolist()
    assert all(sample['object_phase'] == 'carried' for sample in edge['samples'])
    for sample in edge['samples']:
        np.testing.assert_allclose(sample['piece_state']['part_world_transform'], np.array(sample['TCP_world']) @ attachment)
    assert all(call[1:] == (True, True) for call in world.calls if call[0] == 'carried')


def test_release_is_manifest_pose_and_contact_scope_ends_after_start():
    world = FakeWorld()
    edge = path.validate_edge(world, candidate('pre_place'), candidate('place'), np.eye(4))
    assert edge['segment_ok']
    assert edge['boundary_event']['event'] == 'deterministic_manifest_release'
    np.testing.assert_array_equal(edge['boundary_event']['snapshot']['piece_state']['part_world_transform'], world.goal)
    assert world.calls[-1] == ('released', True, False)
    world.calls = []
    edge = path.validate_edge(world, candidate('place'), candidate('retreat_place', .2), None)
    assert edge['segment_ok']
    released = [call for call in world.calls if call[0] == 'released']
    assert released[0] == ('released', True, False)
    assert all(call == ('released', False, False) for call in released[1:])


def test_case2_world_rigid_rotation_predecessors_and_goal(monkeypatch):
    scene = ik.build_case2_static_scene('v2')
    tasks, frames = ik.endpoint_tasks(scene)
    records = {r['id']: r for r in ik.json.loads((ik.ROOT / frames['manifest_path']).read_text())['parts']}
    task = next(task for task in tasks if task['part'] == 'P3' and task['variant'] == 'nominal')
    poses = {}
    passive_calls = []
    def passive_check(*args):
        passive_calls.append(1)
        return {'unexpected': [{'object': 'P3', 'category': 'other_HOME_environment'}], 'contacts': []}
    robots = {'UR5e': {'body': 1, 'tcp_link_index': 13, 'home_joints_rad': [0.]*6},
              'Fanuc': {'body': 2, 'arm_joint_indices': [0, 1, 2, 3, 4, 5], 'home_joints_rad': [0.]*6}}
    api = SimpleNamespace(required_installed_parts=ik.required_installed_parts, joint_limits=lambda _: [(-6.28, 6.28)]*6,
                          set_pose=lambda body, transform: poses.__setitem__(body, np.array(transform)), set_joints=lambda *args: None,
                          in_limits=ik.in_limits, passive_home_collision_check=passive_check,
                          collision_check=lambda *args: collision())
    ids = {obj['name']: obj['name'] for obj in scene['physical_objects']}
    world = path.TaskScene(api, scene, {'object_ids': ids}, robots, task, records)
    monkeypatch.setattr(world, 'tool', lambda closed: {'closed': closed})
    monkeypatch.setattr(path.p, 'performCollisionDetection', lambda: None)
    monkeypatch.setattr(path.p, 'getJointState', lambda *args: (0.,))
    tcp = np.eye(4); tcp[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]; tcp[:3, 3] = [.3, .2, 1.]
    monkeypatch.setattr(path, 'link_transform', lambda *args: tcp)
    world.reset('source')
    assert world.installed == ['P0', 'P1', 'P2']
    for part in ('P1', 'P2'):
        np.testing.assert_array_equal(poses[part], scene['goal_transforms'][part])
    attachment = np.eye(4); attachment[0, 3] = .1
    result = world.check([0.]*6, 'carried', True, attachment, True)
    np.testing.assert_allclose(poses['P3'][:3, 3], [.3, .3, 1.])
    np.testing.assert_allclose(result['piece_state']['part_world_transform'], tcp @ attachment)
    assert not result['piece_state']['part_at_nominal_goal']
    world.reset('released')
    result = world.check([0.]*6, 'released', False)
    np.testing.assert_array_equal(poses['P3'], task['goal_part_world_transform'])
    assert result['piece_state']['part_at_nominal_goal']
    assert len(passive_calls) == 1
    assert not result['piece_state']['other_robot_HOME_collision']['unexpected']
    moving_hit = collision()
    moving_hit['collision_free'] = False
    moving_hit['unexpected'] = moving_hit['part_environment']['unexpected'] = [{'pair': ['other_HOME/L6', 'P3'], 'classification': 'other_robot_part_collision'}]
    api.collision_check = lambda *args: moving_hit
    assert not world.check([0.]*6, 'carried', True, attachment, True)['collision_free']
    assert len(passive_calls) == 1
    for part in ('P1', 'P2'):
        np.testing.assert_array_equal(poses[part], scene['goal_transforms'][part])


@pytest.mark.parametrize('mode,expected', [('alternate', path.FOUND), ('all_fail', path.NOT_FOUND), ('endpoints', path.ENDPOINTS)])
def test_chain_search_uses_alternate_branches_and_distinct_statuses(monkeypatch, mode, expected):
    world = FakeWorld()
    layers = {name: [candidate(name), candidate(name, .1, 1)] for name in path.CHAIN[1:-1]}
    inventory = [{'endpoint': name, 'candidate_count': 2} for name in layers]
    monkeypatch.setattr(path, 'endpoint_inventory', lambda world: (inventory, layers))
    def edge(world, start, end, attachment, max_step):
        good = mode != 'all_fail' and (end['name'] != 'pre_grasp' or end['id'] == 1)
        row = {'from': start['name'], 'to': end['name'], 'segment_ok': good,
               'first_failed_sample': None if good else {'sample_index': 3, 'alpha': .3}}
        if end['name'] == 'grasp':
            row['boundary_event'] = {'snapshot': {'TCP_world': np.eye(4).tolist()}}
        return row
    monkeypatch.setattr(path, 'validate_edge', edge)
    result = path.search_task(world, endpoints_only=mode == 'endpoints')
    assert result['status'] == expected
    if mode == 'alternate':
        assert result['selected_configurations'][1]['id'] == 1
        assert [q['name'] for q in result['selected_configurations']] == list(path.CHAIN)
        assert len(result['selected_edge_indices']) == 7
        assert result['first_failure']['sample']['sample_index'] == 3
    elif mode == 'endpoints':
        assert not result['explored_edges']
    else:
        assert result['finite_search_exhausted'] and result['blocking_frontier_failures']


def test_exact_joint_representation_keeps_limits_and_rejects_invalid_density():
    q = path.nearest_representation([-3.]*6, [3.]*6, [(-6.28, 6.28)]*6)
    np.testing.assert_allclose(q, [-3. + 2*np.pi]*6)
    with pytest.raises(ValueError):
        path.sample_intervals([0.]*6, [1.]*6, 0.)


def test_report_deduplication_retains_failure_witnesses_and_exact_pose_rules():
    import runpy
    root = ik.ROOT
    setup = runpy.run_path(str(root / 'scripts/case2/diagnostics/check_case2_sampled_joint_path.py'))
    world = FakeWorld(fail_middle=True)
    edge = path.validate_edge(world, candidate('HOME_start'), candidate('pre_grasp', 1.), None)
    static = {'unexpected': [], 'contacts': [{'minimum_distance_m': -.0030000071690345492}]}
    for snapshot in edge['samples'] + [edge['first_failed_sample']]:
        snapshot['piece_state']['other_robot_HOME_collision'] = copy.deepcopy(static)
    witnesses = copy.deepcopy(edge['first_failed_sample']['collisions']['unexpected'])
    task = {'source_part_world_transform': np.eye(4).tolist(), 'goal_part_world_transform': np.eye(4).tolist(),
            'endpoint_inventory': [], 'explored_edges': [edge],
            'first_failure': {'sample': copy.deepcopy(edge['first_failed_sample'])}}
    report = setup['compact_report']({'tasks': [task]})
    assert len(edge['samples']) == edge['first_failed_sample']['sample_index'] + 1
    assert task['passive_static_HOME_report'] == static
    assert edge['samples'][0]['piece_state']['part_world_transform_rule'] == 'task.source_part_world_transform'
    assert 'part_world_transform' in edge['first_failed_sample']['piece_state']
    assert edge['first_failed_sample']['collisions']['unexpected'] == witnesses
    assert task['first_failure']['sample']['collisions']['unexpected'] == witnesses
    before_second_pass = copy.deepcopy(report)
    setup['compact_report'](report)
    assert report == before_second_pass
