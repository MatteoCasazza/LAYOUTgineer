"""Explicit action orchestration: fake physics, independent timing and no resets."""
import copy
import hashlib
import json
from pathlib import Path
import pytest

from thesis.benchmarks.case2_cycle_candidate import from_v1, validate, fingerprint
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_timing_profile import load_timing_profile
from test_case2_cycle_v2 import FakeCycle
from test_case2_single_task_adapter import serial_candidate


def candidate():
    old = serial_candidate(); actions = []; previous = None
    for task in ('P1','P2','P4','P3','P5','P6','P7'):
        actions.append({'id': task, 'kind': 'task', 'task': task, 'after': [previous] if previous else []})
        previous = task
        if task in ('P5','P6','P7'):
            robot = 'UR5e' if task == 'P6' else 'Fanuc'
            previous = 'park_'+robot+'_after_'+task
            actions.append({'id': previous, 'kind': 'parking', 'robot': robot, 'target': 'HOME', 'after': [task]})
    return from_v1(old, actions)


def test_versioned_nominal_candidate_matches_DIRECT_identity_and_parking_DAG():
    path = Path(__file__).resolve().parents[1]/'src/thesis/configs/case2_cycle_nominal_candidate_v2.json'
    canonical, _, domain = validate(json.loads(path.read_text()))
    assert domain['in_domain'] is True and domain['validation_complete']
    assert fingerprint(canonical) == '5740d39ed59814c6f584ed72b28d3ee27e1688635ace2fe5537ebff9d7d8a19b'
    parking = [a for a in canonical['schedule']['actions'] if a['kind'] == 'parking']
    assert [a['id'] for a in parking] == ['park_Fanuc_after_P5', 'park_UR5e_after_P6', 'park_Fanuc_after_P7']
    assert all(a['target'] == 'HOME' for a in parking)


def evaluate(c=None, fail=None, **kwargs):
    sessions = []
    def factory(projected, ledger):
        scene = FakeCycle(projected, ledger, fail); sessions.append(scene); return scene
    result = Case2Evaluator(variant='case2_cycle_v2', cycle_backend=factory, progress=None,
        task_budget=MotionBudget(max_samples=2048, max_segments=128),
        candidate_budget=CandidateBudget(max_samples=20000), **kwargs).evaluate(c or candidate())
    return result, sessions


def test_explicit_actions_preserve_state_and_include_parking_and_dwell_time():
    c = candidate(); saved = copy.deepcopy(c)
    result, scenes = evaluate(c)
    assert result['evaluation_status'] == 'pass', result['failure_reasons']
    assert c == saved and scenes[0].initial_calls == 1
    assert len(result['actions']) == 10 and len(result['connections']) == 45
    assert len(result['events']) == 14 and len(result['inventory_transitions']) == 7
    assert not any(e['to'] == 'HOME_end' for e in result['connections'])
    for action in result['actions']:
        assert action['duration_s'] > 0 and action['status'] == 'pass'
    assert result['makespan_s'] == pytest.approx(sum(a['duration_s'] for a in result['actions']))
    # Independent triangular timing for this fake's small displacements.
    profile = load_timing_profile(); expected = 0.
    for edge in result['connections']:
        d = max(abs(x-y) for x,y in zip(edge['from_joints_rad'], edge['target_joints_rad']))
        expected += 2*(d/profile['joint_motion'][edge['robot']]['acceleration_rad_s2'])**.5
    expected += sum(profile['tool_durations_s']['vacuum_on' if e['event'] == 'grasp' else 'vacuum_off']
                    if e['robot'] == 'Fanuc' else profile['tool_durations_s']['HandE_close' if e['event'] == 'grasp' else 'HandE_open']
                    for e in result['events'])
    assert result['makespan_s'] == pytest.approx(expected)
    for left,right in zip(result['actions'], result['actions'][1:]):
        assert left['end_time_s'] == right['start_time_s']
    p6 = next(s for s,r,t,stage in scenes[0].plans if t == 'P6' and stage == 'pre_grasp')
    assert p6['robots']['Fanuc']['joints_rad'] == scenes[0].homes['Fanuc']
    assert p6['inventory']['P5'] == 'installed_goal'
    parking = next(s for s,r,t,stage in scenes[0].plans if stage == 'park_Fanuc_after_P5')
    assert parking['robots']['UR5e']['joints_rad'] != scenes[0].homes['UR5e']


def test_no_implicit_final_HOME_is_appended():
    c = candidate(); c['schedule']['actions'].pop()
    result, scenes = evaluate(c)
    assert result['evaluation_status'] == 'incomplete'
    assert 'final_HOME_missing_explicit_parking:Fanuc' in result['failure_reasons']
    assert result['makespan_s'] is None and len(result['inventory_transitions']) == 7
    assert len(scenes[0].plans) == 44


@pytest.mark.parametrize('change', ['future_dependency','serial_dependency','duplicate','manifest_DAG'])
def test_invalid_actions_rejected_before_backend(change):
    c = candidate(); actions = c['schedule']['actions']
    if change == 'future_dependency': actions[0]['after'] = ['P2']
    elif change == 'serial_dependency': actions[1]['after'] = []
    elif change == 'duplicate': actions[1]['id'] = 'P1'
    else: actions[0]['task'], actions[1]['task'] = 'P2', 'P1'
    result, scenes = evaluate(c)
    assert result['evaluation_status'] == 'configuration_error' and not scenes


def test_failed_retreat_does_not_commit_and_stops_following_actions():
    result, _ = evaluate(fail=('P5', 'initial_retreat'))
    assert result['evaluation_status'] == 'collision' and result['makespan_s'] is None
    assert [a['task'] for a in result['inventory_transitions']] == ['P1','P2','P4','P3']
    assert result['actions'][-1]['id'] == 'P5' and result['inventory']['P5'] == 'source'


def test_parking_collision_stops_before_next_pick():
    result, _ = evaluate(fail=('final', 'motion'))
    assert result['evaluation_status'] == 'collision'
    assert result['actions'][-1]['id'] == 'park_Fanuc_after_P5'
    assert result['inventory']['P6'] == 'source' and result['makespan_s'] is None


def test_layout_allocation_and_order_are_part_of_candidate_identity():
    c = candidate(); original = fingerprint(c)
    for field in ('layout','allocation','schedule'):
        changed = copy.deepcopy(c)
        if field == 'layout': changed[field]['Fanuc_base']['x'] += .001
        elif field == 'allocation': changed[field]['P6']['grasp_variant'] = 'different'
        else: changed[field]['actions'][0]['id'] = 'different'
        assert fingerprint(changed) != original


def test_without_reference_live_planner_requests_fresh_IK():
    result, scenes = evaluate()
    assert result['planning_mode'] == 'fresh_IK_and_joint_paths'
    assert result['computation']['ik_trials'] == 42
    assert len(scenes[0].plans) == 45


@pytest.mark.parametrize('change', ['layout', 'allocation', 'order', 'seed', 'profile', 'hash'])
def test_reference_identity_rejected_before_backend(monkeypatch, change):
    from thesis.benchmarks.case2_timing_profile import validate_timing_profile
    c = candidate()
    bundle = {'schema': 'case2_cycle_proposals_v1', 'candidate_sha256': fingerprint(c),
        'timing_profile_sha256': validate_timing_profile(load_timing_profile())['sha256'],
        'seed': 7, 'input_sha256': {}, 'actions': {a['id']: [] for a in c['schedule']['actions']}}
    if change in ('layout', 'allocation', 'order'):
        # An otherwise well-formed bundle for a different complete identity.
        other = copy.deepcopy(c)
        if change == 'layout': other['layout']['Fanuc_base']['x'] += .001
        if change == 'allocation': other['allocation']['P6']['grasp_variant'] = 'P6_X_minus_candidate'
        if change == 'order': other['schedule']['actions'][0]['id'] = 'other_P1'
        bundle['candidate_sha256'] = fingerprint(other)
    elif change == 'seed': bundle['seed'] = 8
    elif change == 'profile': bundle['timing_profile_sha256'] = 'different'
    raw = json.dumps(bundle).encode()
    descriptor = {'path': 'virtual_reference.json', 'sha256': hashlib.sha256(raw).hexdigest()}
    if change == 'hash': descriptor['sha256'] = 'different'
    original_read = Path.read_bytes
    monkeypatch.setattr(Path, 'read_bytes', lambda self: raw if self.name == 'virtual_reference.json' else original_read(self))
    result, scenes = evaluate(trajectory_reference=descriptor)
    assert result['evaluation_status'] == 'configuration_error' and not scenes


def test_changed_layout_without_reference_calls_new_IK_and_paths():
    c = candidate(); c['layout']['Fanuc_base']['x'] += .00001
    result, scenes = evaluate(c)
    assert result['evaluation_status'] == 'pass'
    assert result['computation']['ik_trials'] == 42 and len(scenes[0].plans) == 45
    assert scenes[0].candidate['layout'] == c['layout']


def test_source_and_fixture_relocation_materializes_new_frames():
    from thesis.benchmarks.case2_cycle_general_pybullet import relocate_scene
    from test_case2_cycle_v2 import matrix
    scene = {'frames': {'source_P6': matrix(0.), 'fixture': matrix(0.), 'assembly': matrix(0.)},
        'source_stations': {'source_P6': {'world_transform': matrix(0.)}},
        'physical_objects': [{'name': p, 'world_transform': matrix(0.)}
                             for p in ('P6','candidate_P6_base','candidate_P6_neck','P0','assembly_fixture')],
        'goal_transforms': {'P6': matrix(0.)}}
    delta = relocate_scene(scene, {'source_P6': {'x': 1., 'y': 0., 'yaw': 0.},
                                   'assembly_fixture': {'x': 2., 'y': 0., 'yaw': 0.}})
    assert set(delta) == {'source_P6', 'assembly_fixture'}
    assert scene['goal_transforms']['P6'] == matrix(2.)
    assert scene['source_stations']['source_P6']['world_transform'] == matrix(1.)
    assert all(o['world_transform'] == matrix(1. if o['name'] in ('P6','candidate_P6_base','candidate_P6_neck') else 2.)
               for o in scene['physical_objects'])
