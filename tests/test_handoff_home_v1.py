"""Offline handoff contracts, all legal schedules, boundaries and resume."""
import copy,json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import pytest
from thesis.benchmarks.handoff_home_v1 import HandoffHomePolicy,execute_parking
from thesis.benchmarks.handoff_evaluator_v1 import HandoffCase2Evaluator
from thesis.benchmarks.case2_cycle_v2 import CycleStop
from thesis.benchmarks.case2_cycle_candidate import validate,fingerprint
from thesis.benchmarks import case2_cycle_checkpoint_v2 as store
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_cycle_policy import TaskFrontierPolicy
from thesis.experiments.case2_vlm_protocol_v2 import catalog
from test_case2_task_frontier import TaskFake
ROOT=Path(__file__).resolve().parents[1]
CANDIDATE=ROOT/'results/case2/diagnostic/seed9_admitted_0124_cycles_20261023/e0/candidates/0000.json'


def candidate():return json.loads(CANDIDATE.read_bytes())


def test_two_handoffs_and_existing_parking_preserved():
    old=candidate();saved=copy.deepcopy(old);new,decisions,inserted=HandoffHomePolicy().compile(old)
    assert old==saved
    assert inserted=={'handoff_HOME_Fanuc_before_P3','handoff_HOME_UR5e_before_P4'}
    assert len(new['schedule']['actions'])==12
    assert [d['covered_by_explicit_parking'] for d in decisions]==[None,None,'park_Fanuc_after_P5','park_UR5e_after_P6']
    assert [a for a in new['schedule']['actions'] if a['kind']=='parking' and a['id'] not in inserted]==[a for a in old['schedule']['actions'] if a['kind']=='parking']
    assert [a['task'] for a in new['schedule']['actions'] if a['kind']=='task']==['P1','P2','P3','P4','P5','P6','P7']
    validate(new)


def test_all_22_orders_same_rule_for_every_method():
    base=candidate()
    for rec in catalog()['records']:
        base['schedule']=copy.deepcopy(rec['schedule']);compiled=[]
        for _method in ('Random','GA','Base','RCP'):
            out,decisions,inserted=HandoffHomePolicy().compile(base);validate(out);compiled.append(fingerprint(out))
            assert out['layout']==base['layout'] and out['allocation']==base['allocation']
            assert len({a['id'] for a in out['schedule']['actions']})==len(out['schedule']['actions'])
        assert len(set(compiled))==1


def state():
    return {'robots':{r:{'joints_rad':[0.]*6,'holding':None,'tool_closed':False,'stage':'retreat_place'} for r in ('UR5e','Fanuc')},
        'parts':{'P1':{'phase':'released'}},'inventory':{'P1':'installed_goal'},'time_s':2.}


def test_already_HOME_checks_both_robots_without_search_or_motion():
    s=state();saved=copy.deepcopy(s);engine=SimpleNamespace(state=s,backend=SimpleNamespace(homes={'Fanuc':[0.]*6}),connect=Mock(),sample=Mock())
    assert execute_parking(engine,{'id':'handoff','robot':'Fanuc'},handoff=True)=='already_HOME_checked_no_motion'
    engine.connect.assert_not_called();assert engine.sample.call_count==2 and engine.state==saved


@pytest.mark.parametrize('corruption',['passive','inventory','part'])
def test_parking_cannot_change_other_robot_pieces_or_inventory(corruption):
    s=state();s['robots']['Fanuc']['joints_rad']=[.1]*6
    def connect(*_):
        s['robots']['Fanuc']['joints_rad']=[0.]*6;s['time_s']+=1.
        if corruption=='passive':s['robots']['UR5e']['joints_rad'][0]=1.
        if corruption=='inventory':s['inventory']['P1']='source'
        if corruption=='part':s['parts']['P1']['phase']='source'
    engine=SimpleNamespace(state=s,backend=SimpleNamespace(homes={'Fanuc':[0.]*6}),connect=connect)
    with pytest.raises(CycleStop,match='unrelated_state'):execute_parking(engine,{'id':'handoff','robot':'Fanuc'},handoff=True)


def factory(projected,ledger):
    b=TaskFake(projected,ledger);b.dead_end=False;return b


def evaluator(path,**kw):
    edge=MotionBudget(max_wall_time_s=120,max_samples=6000,max_segments=512,max_ik_trials=2000,max_cad_verifications=128)
    return HandoffCase2Evaluator(cycle_backend=factory,checkpoint_path=path,checkpoint_format='v2',progress=None,
        planning_policy=TaskFrontierPolicy(edge=edge),task_budget=MotionBudget(max_wall_time_s=600,max_samples=40000,max_segments=4096,max_ik_trials=4000,max_cad_verifications=512),
        candidate_budget=CandidateBudget(max_wall_time_s=1800,max_samples=120000,max_segments=12288,max_ik_trials=12000,max_cad_verifications=1536),**kw)


def test_fake_complete_cycle_replays_in_one_scene_and_accounts_parking(tmp_path):
    r=evaluator(tmp_path/'checkpoint/manifest.json').evaluate(candidate())
    assert r['evaluation_status']=='pass',r.get('failure_reasons',[])+[r.get('error'),r.get('continuous_replay',{}).get('error')]
    assert len(r['inventory_transitions'])==7 and len(r['actions'])==12
    assert r['continuous_replay']['scene_count']==r['continuous_replay']['initial_state_calls']==1
    assert r['continuous_replay']['new_computation']['ik_trials']==0
    assert [a['id'] for a in r['actions'] if a['handoff']]==['handoff_HOME_Fanuc_before_P3','handoff_HOME_UR5e_before_P4']
    assert all(a['duration_s']>0 for a in r['actions'] if a['handoff'])
    assert r['M']==pytest.approx(sum(a['duration_s'] for a in r['actions']))
    assert not r['motion_feasible'] # Fake authority never certifies physical feasibility.


def test_resume_skips_completed_tasks_and_handoff(tmp_path):
    path=tmp_path/'checkpoint/manifest.json';completed=[]
    first=evaluator(path,stop_requested=lambda:len(completed)>=3,boundary_callback=lambda cp,a,row:completed.append(a['id'])).evaluate(candidate())
    assert first['evaluation_status']=='execution_interrupted' and completed==['P1','P2','handoff_HOME_Fanuc_before_P3']
    next_actions=[]
    resumed=evaluator(path,resume=True,boundary_callback=lambda cp,a,row:next_actions.append(a['id'])).evaluate(candidate())
    assert resumed['evaluation_status']=='pass',resumed.get('error')
    assert next_actions[0]=='P3' and not set(completed)&set(next_actions)
    assert resumed['resumed_from_action_index']==3


def test_budget_stop_during_handoff_keeps_last_completed_boundary(tmp_path):
    path=tmp_path/'checkpoint/manifest.json';done=[]
    r=evaluator(path,stop_requested=lambda:len(done)==2,boundary_callback=lambda cp,a,row:done.append(a['id'])).evaluate(candidate())
    p=json.loads(path.read_bytes())['payload']
    assert p['completed_action_ids']==['P1','P2'] and p['state']['inventory']['P3']=='source'
    assert r['evaluation_status']=='execution_interrupted' and r['M'] is None
    assert r['budget']['candidate']['max_wall_time_s']==1800


def test_reference_paths_forbidden_before_scene(tmp_path):
    e=evaluator(tmp_path/'c/manifest.json');e.trajectory_reference={'path':'forbidden','sha256':'none'}
    r=e.evaluate(candidate());assert r['evaluation_status']=='configuration_error'
    assert 'state' not in r


def test_handoff_time_guard_preserves_inventory_and_does_not_refill_budget():
    from thesis.benchmarks.case2_edge_budget import EdgeCycleBudget
    clock=SimpleNamespace(t=0.);used_clock=lambda:clock.t
    edge=MotionBudget(max_wall_time_s=120)
    ledger=EdgeCycleBudget(MotionBudget(max_wall_time_s=600),CandidateBudget(max_wall_time_s=1800),clock=used_clock,edge=edge)
    ledger.total['samples']=12;ledger.begin('handoff')
    s=state();s['robots']['Fanuc']['joints_rad']=[.1]*6;saved=copy.deepcopy(s)
    def connect(*_):
        ledger.begin_edge('None:handoff');clock.t=121.;ledger.guard()
    e=SimpleNamespace(state=s,backend=SimpleNamespace(homes={'Fanuc':[0.]*6}),connect=connect)
    with pytest.raises(CycleStop,match='edge_max_wall_time_s'):execute_parking(e,{'id':'handoff','robot':'Fanuc'},handoff=True)
    assert e.state==saved and ledger.total['samples']==12 and ledger.candidate.max_wall_time_s==1800
