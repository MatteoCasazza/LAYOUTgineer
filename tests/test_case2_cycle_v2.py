"""Full v2 orchestration with fake physical checks; no DIRECT or asset edits."""
import copy
import json

import pytest

from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_cycle_v2 import CycleBudget, CycleEngine, CycleStop
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from test_case2_single_task_adapter import serial_candidate


def matrix(x):
    return [[1.,0.,0.,x],[0.,1.,0.,0.],[0.,0.,1.,0.],[0.,0.,0.,1.]]


class FakeCycle:
    homes = {'UR5e': [0.]*6, 'Fanuc': [0.]*6}
    def __init__(self, candidate, ledger, fail=None):
        self.candidate, self.ledger, self.fail = candidate, ledger, fail
        self.goals = {f'P{i}': matrix(i) for i in range(8)}
        self.plans, self.checks, self.applied, self.initial_calls = [], [], [], 0
    def __enter__(self): return self
    def __exit__(self, *args): pass
    def reset(self, *args): raise AssertionError('No reset between tasks')
    def initial_state(self):
        self.initial_calls += 1
        return {'schema': 'case2_persistent_state_v2', 'time_s': 0.,
            'robots': {r: {'joints_rad': [0.]*6, 'tool_closed': False, 'holding': None, 'stage': 'HOME_start'} for r in self.homes},
            'parts': {f'P{i}': {'phase': 'released' if i == 0 else 'source', 'world_transform': self.goals['P0'] if i == 0 else matrix(-i),
                'holder': None, 'attachment': None} for i in range(8)},
            'inventory': {f'P{i}': 'installed_goal' if i == 0 else 'source' for i in range(8)}}
    def apply(self, state): self.applied.append(copy.deepcopy(state))
    def check(self, state, robot, task, phase, contact=False):
        self.checks.append((copy.deepcopy(state), robot, task, phase))
        status = 'collision' if self.fail == (task, phase) or self.fail == ('final', phase) and task is None else 'pass'
        for pid, part in state['parts'].items():
            if part['phase'] == 'carried': part['world_transform'] = matrix(state['robots'][part['holder']]['joints_rad'][0])
        return {'status': status, 'state': copy.deepcopy(state), 'waiting_robot': {'checked': True},
                'snapshot': {'collision_free': status == 'pass'}}
    def candidates(self, state, robot, task, stage, ledger):
        ledger.charge('ik_trials')
        q = list(state['robots'][robot]['joints_rad']); q[0] += .01
        return [{'joints_rad': q}]
    def plan(self, state, robot, task, stage, target, ledger, **kwargs):
        self.plans.append((copy.deepcopy(state), robot, task, stage))
        ledger.charge('segments')
        q0 = state['robots'][robot]['joints_rad']
        samples = []
        for i in range(11):
            ledger.charge('samples')
            q = [(1-i/10)*a+i/10*b for a,b in zip(q0,target)]
            samples.append({'joints_rad': q, 'alpha': i/10, 'collision_free': True})
        return {'status': 'pass', 'legs': [{'segment_ok': True, 'samples': samples}]}
    def tool_event(self, state, task, robot, event):
        state = copy.deepcopy(state)
        arm, part = state['robots'][robot], state['parts'][task]
        if event == 'grasp':
            arm.update(holding=task, tool_closed=True)
            part.update(phase='carried', holder=robot, attachment=matrix(0.))
        else:
            arm.update(holding=None, tool_closed=False)
            part.update(phase='released', holder=None, attachment=None, world_transform=self.goals[task])
        return state


def evaluate(fail=None, c=None, **kwargs):
    sessions = []
    def factory(candidate, ledger):
        scene = FakeCycle(candidate, ledger, fail)
        sessions.append(scene)
        return scene
    result = Case2Evaluator(variant='case2_cycle_v2', cycle_backend=factory,
        task_budget=MotionBudget(max_segments=128, max_samples=512), progress=None, **kwargs).evaluate(c or serial_candidate())
    return result, sessions


def test_complete_cycle_persists_both_robots_and_commits_before_final_HOME():
    original = serial_candidate(); saved = copy.deepcopy(original)
    result, sessions = evaluate(c=original)
    assert original == saved
    assert result['evaluation_status'] == 'pass', result.get('error')
    assert result['variant'] == 'case2_cycle_v2' and result['simulation_complete']
    assert result['makespan_s'] == result['cycle_time_s'] > 0
    assert len(result['inventory_transitions']) == 7
    scene = sessions[0]
    assert scene.initial_calls == 1
    assert [(task, stage) for _, _, task, stage in scene.plans if stage == 'HOME_end'] == [(None, 'HOME_end'), (None, 'HOME_end')]
    assert all(stage != 'HOME_end' for _, _, task, stage in scene.plans if task)
    p1_commit = result['inventory_transitions'][0]
    p2_start = next(state for state, _, task, stage in scene.plans if task == 'P2' and stage == 'pre_grasp')
    assert p2_start['robots'] == p1_commit['state']['robots']
    assert p2_start['parts']['P1']['world_transform'] == scene.goals['P1']
    assert p2_start['inventory']['P1'] == 'installed_goal'
    assert p2_start['robots']['Fanuc']['joints_rad'] != scene.homes['Fanuc']
    # A later Fanuc task must retain the now non-HOME UR5e state too.
    last_committed = p1_commit['state']
    for task in [b[0] for b in original['schedule']['batches']]:
        incoming = next(s for s, _, pid, stage in scene.plans if pid == task and stage == 'pre_grasp')
        if task != 'P1': assert incoming['robots'] == last_committed['robots']
        last_committed = next(c['state'] for c in result['inventory_transitions'] if c['task'] == task)
    assert all(arm['joints_rad'] == scene.homes[r] for r,arm in result['state']['robots'].items())
    assert result['inventory_transitions'][-1]['time_s'] < result['makespan_s']
    json.dumps(result, allow_nan=False)


@pytest.mark.parametrize('failure', [('P1', 'release'), ('P1', 'initial_retreat')])
def test_failed_release_or_retreat_never_commits_inventory(failure):
    result, sessions = evaluate(fail=failure)
    assert result['evaluation_status'] == 'collision'
    assert not result['inventory_transitions'] and result['inventory']['P1'] == 'source'
    assert result['makespan_s'] is None and not result['simulation_complete']
    assert all(pid in ('P1',) for _, _, pid, _ in sessions[0].plans)


def test_final_HOME_failure_keeps_installed_inventory_but_no_makespan():
    result, _ = evaluate(fail=('final', 'motion'))
    assert result['evaluation_status'] == 'collision'
    assert len(result['inventory_transitions']) == 7
    assert set(result['inventory'].values()) == {'installed_goal'}
    assert result['makespan_s'] is None and not result['simulation_complete']


def test_candidate_samples_shared_with_search_replay_and_tool_holds():
    result, sessions = evaluate(candidate_budget=CandidateBudget(max_samples=70))
    assert result['evaluation_status'] == 'path_search_exhausted'
    assert result['computation']['samples'] == 70
    assert not result['inventory_transitions']
    assert len(sessions) == 1


def test_parallel_batches_are_not_silently_serialized():
    candidate = serial_candidate()
    candidate['schedule']['batches'][2:4] = [['P3', 'P4']]
    result, sessions = evaluate(c=candidate)
    assert result['evaluation_status'] == 'incomplete'
    assert result['failure_reasons'] == ['v2_requires_explicit_singleton_order']
    assert not sessions


def test_v1_default_is_unchanged_and_v2_is_explicit():
    assert Case2Evaluator().variant == 'case2_v1'
    with pytest.raises(ValueError): Case2Evaluator(variant='unknown')
    with pytest.raises(ValueError): Case2Evaluator(cycle_backend=lambda *args: None)
    with pytest.raises(ValueError): Case2Evaluator(variant='case2_cycle_v2', motion_validator=object())


def test_wall_budget_uses_one_global_clock_and_finite_task_scopes():
    now = [0.]
    ledger = CycleBudget(clock=lambda: now[0])
    now[0] = 29.
    ledger.begin('P2')
    now[0] = 58.
    ledger.guard()
    now[0] = 60.
    with pytest.raises(CycleStop): ledger.guard()
    ledger.begin('P3'); now[0] = 241.
    with pytest.raises(CycleStop, match='candidate_max_wall'): ledger.guard()


@pytest.mark.parametrize('change', ['passive_HOME_reset', 'installed_piece_moved', 'early_inventory'])
def test_backend_cannot_silently_change_persistent_state(change):
    ledger = CycleBudget()
    scene = FakeCycle(serial_candidate(), ledger)
    state = scene.initial_state()
    state['robots']['UR5e']['joints_rad'][0] = .4
    original = scene.check
    def wrong(*args, **kwargs):
        row = original(*args, **kwargs)
        if change == 'passive_HOME_reset': row['state']['robots']['UR5e']['joints_rad'] = [0.]*6
        if change == 'installed_piece_moved': row['state']['parts']['P0']['world_transform'] = matrix(.1)
        if change == 'early_inventory': row['state']['inventory']['P1'] = 'installed_goal'
        return row
    scene.check = wrong
    from thesis.benchmarks.case2_timing_profile import load_timing_profile
    engine = CycleEngine(scene, state, ledger, load_timing_profile())
    with pytest.raises(CycleStop): engine.sample(state, 'Fanuc', 'P1', 'motion')
    assert not engine.commits


def test_real_planner_adapter_uses_actual_wait_pose_and_no_HOME_reset():
    from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
    from test_case2_sampled_joint_path import collision
    session = object.__new__(PyBulletCycleSession)
    session.limits = {'Fanuc': [(-2., 2.)]*6}
    ledger = CycleBudget()
    fake = FakeCycle(serial_candidate(), ledger)
    state = fake.initial_state()
    state['robots']['Fanuc']['joints_rad'][0] = .2
    state['robots']['UR5e']['joints_rad'][0] = .4
    state['robots']['Fanuc']['stage'] = 'retreat_place'
    seen, restored = [], []
    def check(trial, robot, task, phase, contact):
        assert trial['robots']['UR5e']['joints_rad'][0] == .4
        seen.append((trial['robots'][robot]['joints_rad'], phase, contact))
        return {'status': 'pass', 'state': trial, 'snapshot': {
            'joints_rad': trial['robots'][robot]['joints_rad'], 'TCP_world': matrix(0.), 'piece_state': {},
            'within_limits': True, 'collision_free': True, 'collisions': collision()}}
    session.check = check
    session.apply = lambda trial: restored.append(copy.deepcopy(trial))
    plan = session.plan(state, 'Fanuc', 'P2', 'pre_grasp', [.3]+[0.]*5, ledger, seed=7)
    assert plan['status'] == 'pass'
    assert seen[0][0] == [.2]+[0.]*5 and seen[-1][0] == [.3]+[0.]*5
    assert restored[-1]['robots'] == state['robots']
    assert ledger.total['segments'] == 1 and ledger.total['samples'] == 11
    assert not any(contact for _, _, contact in seen)
