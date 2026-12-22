"""Work determinism with synthetic geometry/clocks/logging; no DIRECT scene."""
import copy
from dataclasses import replace

import pytest

from thesis.benchmarks.case2_cycle_v2 import CycleBudget, CycleStop
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_work_portfolio import WorkPortfolioBudget, search_work_branches
from thesis.benchmarks.case2_joint_detour import DetourBudget, search_joint_detour
from thesis.benchmarks.case2_cycle_policy import WorkPortfolioPolicy
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from test_case2_joint_detour import ObstacleWorld
from test_case2_cycle_v2 import FakeCycle
from test_case2_cycle_actions import candidate


@pytest.fixture(autouse=True)
def forbid_physics_connections(monkeypatch):
    import pybullet
    def forbidden(*a,**kw):raise AssertionError('Work portfolio tests must not open a physics scene')
    monkeypatch.setattr(pybullet,'connect',forbidden)


class Clock:
    def __init__(self):self.now=0.
    def __call__(self):return self.now
    def advance(self,seconds):self.now+=seconds


def ledger(clock):
    return CycleBudget(MotionBudget(max_wall_time_s=10000.,max_samples=20000,max_segments=2000),
        CandidateBudget(max_wall_time_s=10000.,max_samples=20000,max_segments=2000),clock)


def semantic(value):
    if isinstance(value,dict):return {k:semantic(v) for k,v in value.items() if 'wall' not in k}
    if isinstance(value,list):return [semantic(v) for v in value]
    return value


def synthetic_rrt(check_cost,log_cost,*,guard=120.):
    clock=Clock();parent=ledger(clock)
    options=[{'id':31,'seed':2,'joints_rad':[1.,0.,0.,0.,0.,0.]},
             {'id':8,'seed':5,'joints_rad':[1.1,0.,0.,0.,0.,0.]}]
    calls=[]
    def attempt(c,view,seed):
        calls.append((c['id'],view.detour_direct_only,view.detour_max_proposals))
        class World(ObstacleWorld):
            def check(self,*a,**kw):
                view.charge('samples');clock.advance(check_cost)
                row=super().check(*a,**kw);view.guard();return row
        result=search_joint_detour(World(),{'name':'HOME_start','joint_solution':[0.]*6},
            {'name':'pre_grasp','joint_solution':c['joints_rad']},clock=clock,
            budget=DetourBudget(seed=seed,max_proposals=max(1,view.detour_max_proposals),
                max_nodes=view.detour_max_nodes,max_collision_checks=view.residual()['max_samples'],
                max_wall_time_s=view.residual()['max_wall_time_s']),stop_exceptions=(CycleStop,))
        return {'status':result['status'],'reason':result['reason'],'evidence':result,
            'legs':[result['attempted_edges'][i] for i in result['selected_edge_indices']]}
    report=search_work_branches(options,[0.]*6,attempt,parent,seed=7,clock=clock,
        budget=WorkPortfolioBudget(direct_checks=64,proposals=(1,4,16),nodes=(8,16,32),
            checks=(128,256,512),visit_wall_guard_s=guard,replay_reserve_s=0.,replay_reserve_samples=0),
        progress=lambda *a,**kw:clock.advance(log_cost))
    return report,parent,calls


def test_completed_work_gives_same_order_ranking_paths_witnesses_with_different_speeds_and_logging():
    fast,lf,cf=synthetic_rrt(.0001,0.)
    slow,ls,cs=synthetic_rrt(.02,.3)
    assert fast['status']==slow['status']=='pass'
    assert cf==cs and semantic(fast)==semantic(slow)
    assert lf.total==ls.total
    assert fast['wall_time_s']!=slow['wall_time_s']
    assert all(v['work_complete'] and v['ranking_eligible'] for v in fast['visits'])
    assert [v['phase'] for v in fast['visits'][:2]]==['direct','direct']
    assert all(v['proposals']==0 for v in fast['visits'][:2])
    assert any(v['phase']=='RRT' for v in fast['visits'])
    for v in fast['visits']:
        assert v['cost']['samples']<=v['quota_checks']
        assert v['proposals']<=v['quota_proposals']
        assert v['expansions']<=v['quota_nodes']-1


def test_watchdog_before_work_completed_is_timeout_incomplete_and_not_ranked():
    report,parent,calls=synthetic_rrt(.02,0.,guard=.05)
    assert report['status']=='timeout' and report['completion']=='incomplete'
    assert not report['deterministic_work_exhausted']
    assert len(report['visits'])==1
    visit=report['visits'][0]
    assert not visit['work_complete'] and not visit['ranking_eligible']
    assert 'progress_score' not in visit
    assert visit['cost']['samples']<visit['quota_checks']
    assert report['selected_plan'] is None


def test_logging_time_can_trigger_watchdog_but_never_change_work_decisions_silently():
    report,parent,calls=synthetic_rrt(.0001,.2,guard=.1)
    assert report['status']=='timeout' and report['completion']=='incomplete'
    assert not calls and report['visits'][0]['cost']['samples']==0
    assert not report['visits'][0]['ranking_eligible']


def test_expensive_first_direct_does_not_get_RRT_before_every_other_direct():
    clock=Clock();parent=ledger(clock);calls=[]
    options=[{'id':i,'joints_rad':[i+1.]} for i in range(3)]
    def attempt(c,view,seed):
        calls.append((c['id'],view.detour_direct_only))
        if c['id']==0:
            for _ in range(1000):view.charge('samples')
        view.charge('samples')
        return {'status':'pass' if c['id']==1 else 'path_search_exhausted',
                'reason':'direct_connection_passed' if c['id']==1 else 'max_nodes','legs':['checked']}
    report=search_work_branches(options,[0.],attempt,parent,clock=clock,
        budget=WorkPortfolioBudget(direct_checks=8,replay_reserve_s=0.,replay_reserve_samples=0))
    assert calls==[(0,True),(1,True),(2,True)]
    assert report['status']=='pass' and report['selected_branch_rank']==2
    assert parent.total['samples']==10
    assert report['visits'][0]['reason']=='visit_max_collision_checks'


def test_count_exhaustion_is_deterministic_work_exhaustion_not_timeout():
    clock=Clock();parent=ledger(clock)
    def attempt(c,view,seed):
        for _ in range(1000):view.charge('samples')
    b=WorkPortfolioBudget(direct_checks=3,proposals=(2,),nodes=(4,),checks=(5,),
                          replay_reserve_s=0.,replay_reserve_samples=0)
    r=search_work_branches([{'id':9,'joints_rad':[1.]}],[0.],attempt,parent,budget=b,clock=clock)
    assert r['status']=='path_search_exhausted' and r['reason']=='work_rounds_exhausted'
    assert r['completion']=='complete' and r['deterministic_work_exhausted']
    assert parent.total['samples']==8


def test_parent_work_reserve_is_shared_between_branches():
    clock=Clock();parent=CycleBudget(MotionBudget(max_samples=5),CandidateBudget(max_samples=5),clock)
    def attempt(c,view,seed):
        for _ in range(100):view.charge('samples')
    r=search_work_branches([{'id':0,'joints_rad':[1.]},{'id':1,'joints_rad':[2.]}],
        [0.],attempt,parent,clock=clock,budget=WorkPortfolioBudget(direct_checks=3,replay_reserve_samples=1))
    assert parent.total['samples']==4
    assert [v['quota_checks'] for v in r['visits']]==[3,1]
    assert r['status']=='path_search_exhausted' and r['reason']=='search_collision_check_reserve_reached'


def test_shared_segment_budget_exhaustion_keeps_exact_reason_and_stops_dispatch():
    clock=Clock();parent=CycleBudget(MotionBudget(max_segments=1),CandidateBudget(max_segments=1),clock)
    parent.charge('segments')
    def attempt(c,view,seed):view.charge('segments')
    r=search_work_branches([{'id':0,'joints_rad':[1.]},{'id':1,'joints_rad':[2.]}],
                           [0.],attempt,parent,clock=clock,budget=WorkPortfolioBudget(replay_reserve_samples=0))
    assert r['status']=='path_search_exhausted' and r['reason']=='candidate_max_segments'
    assert r['visit_count']==1 and r['deterministic_work_exhausted']


def test_wall_reserve_without_any_visit_is_incomplete():
    clock=Clock();parent=CycleBudget(MotionBudget(max_wall_time_s=1.),CandidateBudget(max_wall_time_s=1.),clock)
    def attempt(*a):raise AssertionError('No work available')
    r=search_work_branches([{'id':0,'joints_rad':[1.]}],[0.],attempt,parent,clock=clock)
    assert r['status']=='timeout' and not r['deterministic_work_exhausted'] and not r['visits']


def test_CAD_timeout_reason_survives_and_is_not_a_collision_or_work_exhaustion():
    clock=Clock();parent=ledger(clock)
    def attempt(*a):return {'status':'path_search_exhausted','reason':'TimeoutError: CAD query',
        'evidence':{'first_collision_witness':{'classification':'unresolved_concave_part_environment'}}}
    r=search_work_branches([{'id':0,'joints_rad':[1.]}],[0.],attempt,parent,clock=clock)
    assert r['status']=='timeout' and r['completion']=='incomplete'
    assert r['visits'][0]['plan']['evidence']['first_collision_witness']['classification']=='unresolved_concave_part_environment'


def test_new_policy_integrates_all_task_and_parking_edges_with_ordinary_replay():
    scenes=[]
    def factory(c,l):
        s=FakeCycle(c,l);scenes.append(s);return s
    result=Case2Evaluator(variant='case2_cycle_v2',cycle_backend=factory,
        planning_policy=WorkPortfolioPolicy(edge=MotionBudget(max_samples=1024)),progress=None,
        task_budget=MotionBudget(max_samples=5000,max_segments=128),
        candidate_budget=CandidateBudget(max_samples=30000)).evaluate(candidate())
    assert result['evaluation_status']=='pass',result.get('error') or result['failure_reasons']
    assert len(result['branch_portfolios'])==45 and len(result['inventory_transitions'])==7
    assert all(p['search']['schema']=='case2_branch_work_portfolio_v2' for p in result['branch_portfolios'])
    assert scenes[0].initial_calls==1


def test_opt_in_defaults_leave_experimental_wall_limits_unchanged_and_allow_replay_reserve():
    policy=WorkPortfolioPolicy()
    assert policy.edge.max_wall_time_s==MotionBudget().max_wall_time_s==30.
    assert CandidateBudget().max_wall_time_s==240.
    assert policy.edge.max_samples>policy.portfolio.replay_reserve_samples
    assert policy.descriptor()['version']=='case2_branch_work_portfolio_v2'


def test_general_evaluator_propagates_timeout_without_inventory_commit():
    class TimeoutFake(FakeCycle):
        def plan(self,*a,**kw):return {'status':'path_search_exhausted','reason':'max_wall_time_s','legs':[]}
    result=Case2Evaluator(variant='case2_cycle_v2',cycle_backend=TimeoutFake,
        planning_policy=WorkPortfolioPolicy(edge=MotionBudget(max_samples=1024)),progress=None,
        task_budget=MotionBudget(max_samples=5000,max_segments=128)).evaluate(candidate())
    assert result['evaluation_status']=='timeout' and result['completion']=='incomplete'
    assert result['inventory']['P1']=='source' and not result['inventory_transitions']


def test_replay_wall_exhaustion_is_timeout_incomplete_even_after_search_passed():
    class ReplayTimeoutFake(FakeCycle):
        def check(self,state,robot,task,phase,contact=False):
            if task=='P1':raise CycleStop('edge_max_wall_time_s')
            return super().check(state,robot,task,phase,contact)
    result=Case2Evaluator(variant='case2_cycle_v2',cycle_backend=ReplayTimeoutFake,
        planning_policy=WorkPortfolioPolicy(edge=MotionBudget(max_samples=1024)),progress=None,
        task_budget=MotionBudget(max_samples=5000,max_segments=128)).evaluate(candidate())
    assert result['evaluation_status']=='timeout' and result['completion']=='incomplete'
    assert result['branch_portfolios'][0]['search']['status']=='pass'
    assert not result['inventory_transitions'] and result['makespan_s'] is None


def test_interruption_remains_interruption_and_keeps_report_and_seed():
    clock=Clock();parent=ledger(clock);saved=[]
    def attempt(*a):raise CycleStop('requested_interruption','execution_interrupted')
    with pytest.raises(CycleStop) as exc:
        search_work_branches([{'id':23,'seed':19,'joints_rad':[1.]}],[0.],attempt,parent,
                             seed=7,clock=clock,report_sink=saved.append)
    assert exc.value.status=='execution_interrupted'
    assert saved[0]['status']=='execution_interrupted' and saved[0]['completion']=='incomplete'
    assert saved[0]['visits'][0]['IK_seed']==19 and saved[0]['seed']==7


def test_existing_live_plan_adapter_honors_work_controls_without_a_physics_scene():
    from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
    clock=Clock();parent=ledger(clock);options=[{'id':31,'joints_rad':[1.,0.,0.,0.,0.,0.]}]
    world=ObstacleWorld(blocked=True)
    class Backend:
        limits={'Fanuc':world.limits}
        def apply(self,state):pass
        def check(self,state,robot,task,phase,contact=False):
            return {'state':state,'snapshot':world.check(state['robots'][robot]['joints_rad'],phase,contact)}
    state={'robots':{'Fanuc':{'stage':'HOME_start','joints_rad':[0.]*6}}}
    def attempt(c,view,seed):
        return PyBulletCycleSession.plan(Backend(),copy.deepcopy(state),'Fanuc','P1','pre_grasp',
                                        c['joints_rad'],view,seed=seed)
    budget=WorkPortfolioBudget(direct_checks=32,proposals=(2,),nodes=(4,),checks=(64,),
                               replay_reserve_s=0.,replay_reserve_samples=0)
    report=search_work_branches(options,[0.]*6,attempt,parent,budget=budget,clock=clock)
    direct,rrt=report['visits']
    assert direct['plan']['evidence']['budget']['max_nodes']==1
    assert direct['proposals']==0
    assert rrt['plan']['evidence']['budget']['max_proposals']==2
    assert rrt['plan']['evidence']['budget']['max_nodes']==4
    assert rrt['proposals']==2 and rrt['cost']['samples']==3
    assert report['status']=='path_search_exhausted'


@pytest.mark.parametrize('kwargs',[{'direct_checks':0},{'proposals':()}, {'nodes':(0,1,2)},
    {'checks':(1,)},{'visit_wall_guard_s':0.},{'replay_reserve_s':-1.}])
def test_invalid_work_budget_rejected(kwargs):
    with pytest.raises(ValueError):WorkPortfolioBudget(**kwargs)
