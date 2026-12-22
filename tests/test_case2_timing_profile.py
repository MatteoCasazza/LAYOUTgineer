"""Shared simulation timing profile, stationary dwells and incomplete invalid inputs."""
import copy
import importlib.util
import json
from pathlib import Path

import pytest

from thesis.benchmarks.case2_timing_profile import load_timing_profile, validate_timing_profile
from thesis.benchmarks.case2_timed_batch_motion import TimedBatchMotionChecker, TemporalCheckBudget, parse_timed_batch, IncompleteTiming
from thesis.benchmarks.case2_p3_timed_trace import build_p3_timed_trace

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'results/case2/single_task_adapter/p3_return_HOME_report.json'
PATHS = [('joint_motion', r, p) for r in ('UR5e','Fanuc') for p in ('velocity_rad_s','acceleration_rad_s2')]
PATHS += [('tool_durations_s',p) for p in ('HandE_close','HandE_open','vacuum_on','vacuum_off')]
PATHS += [('max_dwell_sample_dt_s',)]


def minimal_request(profile):
    return {'schema':'case2_motion_batch_request_v1','execution_mode':'single',
        'tasks':[{'task_id':'P3','part':'P3','robot':'UR5e'}], 'idle_robots':['Fanuc'],
        'waiting_state':'HOME_open_empty','release_policy':'deterministic_exact_goal_pose',
        'inventory_before_batch':{'P3':'source'},
        'timed_motion':{'time_unit':'s','timing_profile':profile}}


@pytest.mark.parametrize('path',PATHS)
@pytest.mark.parametrize('invalid',[None,0,-1,True,'fast',float('nan'),float('inf')])
def test_invalid_parameters_are_incomplete_before_DIRECT(path, invalid):
    profile = load_timing_profile()
    row = profile
    for key in path[:-1]: row = row[key]
    row[path[-1]] = invalid
    validation = validate_timing_profile(profile)
    assert not validation['validation_complete'] and validation['status']=='incomplete'
    def forbidden(_):
        raise AssertionError('Must not open DIRECT')
    result = TimedBatchMotionChecker(forbidden,progress=None).validate_batch(minimal_request(profile))
    assert result['batch_status']=='incomplete' and not result['validation_complete']
    assert result['temporal']['evidence']['computation']['samples']==0
    assert result['inventory_after']=={'P3':'source'}
    json.dumps(result,allow_nan=False)


@pytest.mark.parametrize('path',PATHS)
def test_absent_parameters_are_incomplete(path):
    profile = load_timing_profile()
    row = profile
    for key in path[:-1]: row=row[key]
    row.pop(path[-1])
    assert not validate_timing_profile(profile)['validation_complete']
    assert TimedBatchMotionChecker(progress=None).validate_batch(minimal_request(profile))['batch_status']=='incomplete'


def test_one_shared_profile_and_fingerprint_no_method_overrides():
    profile = load_timing_profile()
    a,b=validate_timing_profile(profile),validate_timing_profile(copy.deepcopy(profile))
    assert a['validation_complete'] and a['sha256']==b['sha256']
    assert a['profile']['schema']=='case2_timing_profile_v1' and a['profile']['version']==1
    assert a['profile']['scope']=='all_case2_experimental_methods'
    assert not a['hardware_timing_validated']
    profile['method_overrides']={'vlm':{'HandE_close':.1}}
    assert not validate_timing_profile(profile)['validation_complete']


@pytest.fixture(scope='module')
def profiled_trace():
    if not SOURCE.exists(): pytest.skip('Verified local P3 path required')
    return build_p3_timed_trace(json.loads(SOURCE.read_text()),load_timing_profile())


def test_all_dwells_hold_joints_and_shift_only_clock(profiled_trace):
    trace=profiled_trace
    assert trace['simulated_task_duration_s']==trace['arm_motion_duration_s']+1.
    assert trace['tool_wait_duration_s']==1.
    assert len(trace['request']['timed_motion']['trajectories']['P3']['waypoints'])==163
    _,paths,times,defined=parse_timed_batch(trace['request'])
    assert defined and len(times)==163
    assert trace['physical_task_duration_s'] is trace['makespan_s'] is None
    for event in paths['P3']['events']:
        qs=[k['joints'] for k in paths['P3']['waypoints'] if event['time_s']<=k['time_s']<=event['time_s']+event['duration_s']]
        assert len(qs)==6 and all(q==qs[0] for q in qs)


@pytest.mark.parametrize('mutation',['moving','missing_sample','bad_duration','missing_duration','missing_profile'])
def test_invalid_dwells_are_incomplete(profiled_trace,mutation):
    r=copy.deepcopy(profiled_trace['request']);p=r['timed_motion']['trajectories']['P3'];event=p['events'][0]
    if mutation=='moving':
        next(k for k in p['waypoints'] if k['time_s']>event['time_s'])['joints'][0]+=.01
    elif mutation=='missing_sample':
        row=next(k for k in p['waypoints'] if k['time_s']>event['time_s']);p['waypoints'].remove(row)
        r['timed_motion']['sample_times_s'].remove(row['time_s'])
    elif mutation=='bad_duration': event['duration_s']=-1
    elif mutation=='missing_duration': event.pop('duration_s')
    else: r['timed_motion'].pop('timing_profile');r['timed_motion'].pop('timing_profile_sha256')
    result=TimedBatchMotionChecker(progress=None).validate_batch(r)
    assert result['batch_status']=='incomplete'
    assert result['temporal']['evidence']['computation']['samples']==0
    assert result['inventory_after']==r['inventory_before_batch']


def test_DIRECT_profiled_P3_full_task_and_stationary_waits(profiled_trace):
    p=pytest.importorskip('pybullet')
    if not (Path.home()/'Downloads/fanuc_crx_10ia_l.urdf').exists() or not (Path.home()/'Downloads/visual.zip').exists():
        pytest.skip('Audited external Fanuc inputs required')
    spec=importlib.util.spec_from_file_location('_profiled_P3',ROOT/'scripts/case2/diagnostics/check_case2_p3_timed_trace.py')
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    result=mod.run(SOURCE,TemporalCheckBudget(max_samples=200,max_wall_time_s=30.),load_timing_profile())
    json.dumps(result,allow_nan=False)
    assert result['response']['batch_status']=='pass'
    e=result['response']['temporal']['evidence']
    assert e['timing_profile']['sha256']==validate_timing_profile(load_timing_profile())['sha256']
    assert e['timing_profile']['profile']['version']==1 and not e['hardware_timing_validated']
    assert e['computation']['samples']==165 and e['computation']['temporal_instants']==163
    holds=[a for s in e['samples'] for a in s['tool_dwells']]
    assert len(holds)==12 and all(a['stationary'] for a in holds)
    assert all(s['result']['status']=='pass' for s in e['samples'])
    assert result['audit']['Fanuc_HOME_entire_trace'] and result['audit']['Fanuc_checked_sample_count']==165
    assert all(all(a[k] for k in ('joints_exact','TCP_exact','part_pose_exact','HandE_exact')) for a in result['audit']['waypoints']+result['audit']['event_consistency'])
    assert result['simulated_task_duration_s']==profiled_trace['simulated_task_duration_s']
    assert result['physical_task_duration_s'] is result['makespan_s'] is None
    assert not result['motion_feasible'] and result['protected_inputs_unchanged']
    assert e['inventory_update_count']==1 and e['inventory_after']['P3']=='installed_goal'
    assert result['CAD']['new_verifications']==0 and result['CAD']['cache_hits']==result['CAD']['requests']
    assert not p.isConnected(0)



def test_unreadable_or_malformed_profile_is_incomplete():
    from unittest.mock import patch
    with patch.object(Path,'read_text',return_value='{'):
        invalid=load_timing_profile()
    assert not validate_timing_profile(invalid)['validation_complete']
    with patch.object(Path,'read_text',side_effect=FileNotFoundError('fixture')):
        invalid=load_timing_profile()
    assert TimedBatchMotionChecker(progress=None).validate_batch(minimal_request(invalid))['batch_status']=='incomplete'


def test_runtime_piece_drift_during_wait_is_unresolved(profiled_trace):
    from contextlib import contextmanager
    class DriftingScene:
        def home(self,robot): return profiled_trace['request']['timed_motion']['trajectories']['P3']['waypoints'][0]['joints']
        def apply(self,states): self.states=states
        def grasp_attachment(self,pid): return [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
        def check(self,states,**kwargs):
            state=states['P3']
            if state['closed']: self.closed_samples+=1
            return {'status':'pass','evidence':{'witnesses':[], 'tasks':{'P3':{
                'actual_joints':state['joints'],'part_world':[self.closed_samples], 'tool_state':state['closed']}}}}
    @contextmanager
    def factory(_):
        scene=DriftingScene();scene.closed_samples=0;yield scene
    result=TimedBatchMotionChecker(factory,progress=None).validate_batch(profiled_trace['request'])
    assert result['batch_status']=='geometry_unresolved'
    assert result['temporal']['evidence']['inventory_update_count']==0
    assert result['temporal']['evidence']['samples'][-1]['tool_dwells'][0]['stationary'] is False
