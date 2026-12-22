"""Finite joint-space obstruction with a free route around it."""
import copy
from dataclasses import replace

import numpy as np
import pytest

from thesis.benchmarks.case2_joint_detour import DetourBudget, search_joint_detour
from test_case2_sampled_joint_path import FakeWorld, candidate


class ObstacleWorld(FakeWorld):
    def __init__(self, blocked=False):
        super().__init__()
        self.limits = [(-1.5, 1.5)]*6
        self.blocked = blocked
        self.checked = []

    def check(self, q, phase, allow_contact, attachment=None, closed=False):
        snapshot = super().check(q, phase, allow_contact, attachment, closed)
        self.checked.append((list(q), phase, allow_contact, closed))
        if self.blocked or (.35 < q[0] < .65 and abs(q[1]) < .25):
            snapshot['collision_free'] = snapshot['collisions']['collision_free'] = False
            snapshot['collisions']['unexpected'] = [{'category': 'robot_environment', 'pair': ['arm', 'wall']}]
        return snapshot


def test_direct_collides_but_deterministic_intermediate_route_passes():
    a, b = candidate('HOME_start'), candidate('pre_grasp', 1.)
    original = copy.deepcopy((a, b))
    results = [search_joint_detour(ObstacleWorld(), a, b) for _ in range(2)]
    for result in results:
        assert result['status'] == 'pass'
        assert not result['direct']['segment_ok']
        assert result['intermediate_points_rad']
        assert result['first_collision_witness']['collisions']['unexpected'][0]['pair'] == ['arm', 'wall']
        edges = [result['attempted_edges'][i] for i in result['selected_edge_indices']]
        assert edges[0]['samples'][0]['joints_rad'] == a['joint_solution']
        assert edges[-1]['samples'][-1]['joints_rad'] == b['joint_solution']
        for left, right in zip(edges, edges[1:]):
            assert left['samples'][-1]['joints_rad'] == right['samples'][0]['joints_rad']
        for edge in edges:
            assert edge['segment_ok']
            assert len(edge['samples']) == edge['interval_count']+1
            assert edge['max_joint_step_rad'] <= .025+1e-12
            assert all(s['collision_free'] for s in edge['samples'])
    assert (a, b) == original
    for key in ('intermediate_points_rad', 'selected_edge_indices'):
        assert results[0][key] == results[1][key]
    assert results[0]['computation']['collision_checks'] == results[1]['computation']['collision_checks']


def test_direct_pass_skips_search_and_carried_pose_is_preserved():
    world = FakeWorld()
    attachment = np.eye(4); attachment[0, 3] = .04
    result = search_joint_detour(world, candidate('grasp'), candidate('retreat_pick', .2), attachment)
    assert result['status'] == 'pass' and result['direct']['segment_ok']
    assert result['computation']['proposals'] == 0
    assert len(result['attempted_edges']) == 1
    for sample in result['attempted_edges'][0]['samples']:
        np.testing.assert_allclose(sample['piece_state']['part_world_transform'], np.array(sample['TCP_world']) @ attachment)
    assert all(call[1:] == (True, True) for call in world.calls if call[0] == 'carried')


@pytest.mark.parametrize('start_name,end_name,phase', [
    ('grasp', 'retreat_pick', 'carried'), ('place', 'retreat_place', 'released')])
def test_detour_preserves_piece_phase_tool_and_initial_contact_scope(start_name, end_name, phase):
    world = ObstacleWorld()
    attachment = np.eye(4); attachment[1, 3] = .03
    result = search_joint_detour(world, candidate(start_name), candidate(end_name, 1.), attachment)
    assert result['status'] == 'pass' and result['intermediate_points_rad']
    for q, actual_phase, contact, closed in world.checked:
        assert actual_phase == phase
        assert closed == (phase == 'carried')
        if phase == 'released' and contact:
            assert q == candidate(start_name)['joint_solution']
    for index in result['selected_edge_indices']:
        edge = result['attempted_edges'][index]
        for sample in edge['samples']:
            expected = np.array(sample['TCP_world']) @ attachment if phase == 'carried' else world.goal
            np.testing.assert_allclose(sample['piece_state']['part_world_transform'], expected)


@pytest.mark.parametrize('cap,value,reason', [('max_collision_checks', 1, 'max_collision_checks'),
    ('max_nodes', 1, 'max_nodes'), ('max_proposals', 1, 'max_proposals')])
def test_exhaustion_has_no_physical_impossibility_status(cap, value, reason):
    world = ObstacleWorld(blocked=True)
    result = search_joint_detour(world, candidate('HOME_start'), candidate('pre_grasp', 1.),
                                budget=replace(DetourBudget(), **{cap: value}))
    assert result['status'] == 'path_search_exhausted' and result['reason'] == reason
    assert result['computation']['collision_checks'] == len(world.checked)
    assert result['computation']['collision_checks'] <= result['budget']['max_collision_checks']
    assert result['computation']['nodes'] <= result['budget']['max_nodes']
    assert result['computation']['proposals'] <= result['budget']['max_proposals']


def test_wall_cap_checked_after_operation_and_retains_witness():
    world = ObstacleWorld(blocked=True)
    now = [0.]
    original = world.check
    def slow(*args, **kwargs):
        result = original(*args, **kwargs)
        now[0] += 2.
        return result
    world.check = slow
    result = search_joint_detour(world, candidate('HOME_start'), candidate('pre_grasp', 1.),
                                budget=DetourBudget(max_wall_time_s=1.), clock=lambda: now[0])
    assert result['reason'] == 'max_wall_time_s'
    assert result['status'] == 'path_search_exhausted'
    assert result['first_collision_witness']
    assert result['attempted_edges'][0]['interrupted']
    assert len(result['attempted_edges'][0]['samples']) == 1


def test_detours_do_not_grant_contact_at_intermediate_vertices():
    world = ObstacleWorld()
    result = search_joint_detour(world, candidate('pre_grasp'), candidate('grasp', 1.))
    assert result['status'] == 'pass'
    selected = [result['attempted_edges'][i] for i in result['selected_edge_indices']]
    for edge in selected[:-1]:
        assert 'boundary_event' not in edge
    assert selected[-1]['boundary_event']['event'] == 'close_or_vacuum_on'
    # Only arrival at the actual grasp and its closure may allow source contact.
    for q, phase, contact, closed in world.checked:
        if contact:
            assert q == candidate('grasp', 1.)['joint_solution']


@pytest.mark.parametrize('kwargs', [{'seed': True}, {'max_nodes': 0}, {'max_proposals': 1.5},
    {'max_collision_checks': -1}, {'max_wall_time_s': float('nan')}, {'extension_rad': 0}, {'goal_bias': 2}])
def test_invalid_budgets(kwargs):
    with pytest.raises(ValueError):
        DetourBudget(**kwargs)
