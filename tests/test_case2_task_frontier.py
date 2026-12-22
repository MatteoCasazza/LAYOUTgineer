"""Task-frontier fake proofs: post-grasp dead end, payload, release, clocks and budgets."""
import copy
from pathlib import Path
from tempfile import TemporaryDirectory

import pytest

from thesis.benchmarks.case2_cycle_policy import TaskFrontierPolicy, PortfolioCycleEngine, WorkPortfolioPolicy
from thesis.benchmarks.case2_cycle_v2 import CycleStop
from thesis.benchmarks.case2_task_frontier import PhaseLedger
from thesis.benchmarks.case2_edge_budget import EdgeCycleBudget
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_timing_profile import load_timing_profile
from thesis.benchmarks.case2_work_portfolio import WorkPortfolioBudget
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from test_case2_cycle_v2 import FakeCycle, matrix
from test_case2_cycle_actions import candidate
from test_case2_work_portfolio import Clock

ROOT=Path(__file__).resolve().parents[1]


@pytest.fixture(autouse=True)
def no_physics(monkeypatch):
    import pybullet
    monkeypatch.setattr(pybullet,'connect',lambda *a,**kw:pytest.fail('No physics in task-frontier tests'))


class TaskFake(FakeCycle):
    speed=0.;bad_release=False;dead_end=True;bad_replay=False
    def __init__(self,*a):
        super().__init__(*a);self.probes={};self.transport=[];self.event_records=[]
    def candidates(self,state,robot,task,stage,ledger):
        ledger.charge('ik_trials');q=list(state['robots'][robot]['joints_rad'])
        if stage=='pre_grasp':
            return [{'id':71,'joints_rad':[.1]+q[1:]},{'id':8,'joints_rad':[.2]+q[1:]}]
        q[0]+=.01;return [{'id':33,'joints_rad':q}]
    def check(self,state,robot,task,phase,contact=False):
        if hasattr(self.ledger.clock,'advance'):self.ledger.clock.advance(self.speed)
        assert state['inventory'].get(task,'source')=='source' or task is None
        row=super().check(state,robot,task,phase,contact)
        if task:
            part=row['state']['parts'][task]
            if part['phase']=='carried':
                assert row['state']['robots'][robot]['holding']==task
                assert row['state']['robots'][robot]['tool_closed'] and part['attachment'] is not None
                self.transport.append(copy.deepcopy(row['state']))
                trapped=self.dead_end and part.get('branch',1)<.15 and state['robots'][robot]['joints_rad'][0]>.115
                if trapped:row['status']='collision';row['snapshot']['collision_free']=False
            if part['phase']=='released':assert part['world_transform']==self.goals[task]
        return row
    def tool_event(self,state,task,robot,event):
        if event=='grasp':self.probes[task]={'branch':state['robots'][robot]['joints_rad'][0]}
        else:
            assert self.probes[task]['branch']==state['parts'][task]['branch']
            if self.bad_release:raise CycleStop('release_target_contact_mismatch:'+task,'contact_geometry_mismatch')
        out=super().tool_event(state,task,robot,event)
        if event=='grasp':out['parts'][task]['branch']=out['robots'][robot]['joints_rad'][0]
        else:out['parts'][task]['pre_release_transported_world']=copy.deepcopy(state['parts'][task]['world_transform'])
        self.event_records.append((event,copy.deepcopy(out)))
        return out


def engine(cls=TaskFake,*,task='P2',wall=1000.,samples=10000,edge_wall=1000.,logging=0.):
    clock=Clock()
    ledger=EdgeCycleBudget(MotionBudget(max_wall_time_s=wall,max_samples=samples,max_ik_trials=1000,max_segments=2000),
        CandidateBudget(max_wall_time_s=wall,max_samples=samples,max_ik_trials=1000,max_segments=2000),clock,
        edge=MotionBudget(max_wall_time_s=edge_wall,max_samples=samples,max_ik_trials=1000,max_segments=2000))
    backend=cls(candidate(),ledger);state=backend.initial_state()
    state['robots']['UR5e']['joints_rad']=[.7]*6  # Actual passive wait, not HOME.
    state['robots']['UR5e']['stage']='retreat_place'
    policy=TaskFrontierPolicy(edge=ledger.edge,portfolio=WorkPortfolioBudget(direct_checks=32,
        checks=(64,),proposals=(2,),nodes=(8,),replay_reserve_s=0.,replay_reserve_samples=0))
    e=PortfolioCycleEngine(backend,state,ledger,load_timing_profile(),7,
        lambda _:clock.advance(logging),policy=policy)
    return e,backend


def test_dead_end_after_grasp_backtracks_to_retained_parent_and_commits_once_after_retreat():
    e,b=engine();before=copy.deepcopy(e.state)
    e.task('P2',{'robot':'Fanuc'})
    r=e.portfolios[-1]['search']
    assert r['status']=='pass' and len(e.commits)==1 and e.commits[0]['task']=='P2'
    assert any(n['depth']==2 and n['state']['parts']['P2'].get('branch',1)<.15 for n in r['nodes'])
    assert e.events[0]['after']['parts']['P2']['branch']>.15
    assert len(e.connections)==6 and len(e.events)==2
    assert e.state['inventory']['P2']=='installed_goal' and e.state['parts']['P2']['world_transform']==b.goals['P2']
    assert e.state['robots']['UR5e']==before['robots']['UR5e']
    assert all(c['status']=='pass' for c in e.connections)
    assert all(a['target_joints_rad']==c['from_joints_rad'] for a,c in zip(e.connections,e.connections[1:]))
    assert b.transport and all(s['inventory']['P2']=='source' for s in b.transport)
    assert all(s['parts']['P2']['world_transform']==matrix(s['robots']['Fanuc']['joints_rad'][0]) for s in b.transport)
    assert e.events[1]['before']['parts']['P2']['attachment'] is not None
    assert e.events[1]['after']['parts']['P2']['attachment'] is None
    assert e.commits[0]['time_s']==e.state['time_s'] and e.state['robots']['Fanuc']['stage']=='retreat_place'


def test_repeatability_with_different_fake_clock_and_logging_speeds():
    values=[]
    for speed,logging in ((.0001,0.),(.01,.02)):
        class Fake(TaskFake):pass
        Fake.speed=speed;e,b=engine(Fake,logging=logging);e.task('P6',{'robot':'Fanuc'})
        r=e.portfolios[-1]['search']
        values.append(([(v['node'],v['stage'],v['candidate']['id'],v['round'],v['status'],v['cost']) for v in r['visits']],
                       r['selected_node_ids'],e.state,e.ledger.total))
    assert values[0]==values[1]


def test_global_budget_is_shared_and_failure_keeps_owner_inventory_uncommitted():
    e,b=engine(samples=45);initial=copy.deepcopy(e.state)
    with pytest.raises(CycleStop):e.task('P4',{'robot':'Fanuc'})
    assert e.ledger.total['samples']<=45 and e.state==initial
    assert not e.commits and not e.connections and not e.events


def test_watchdog_is_timeout_incomplete_and_not_work_exhausted():
    class Slow(TaskFake):speed=.1
    e,b=engine(Slow,edge_wall=.2)
    with pytest.raises(CycleStop) as error:e.task('P3',{'robot':'Fanuc'})
    assert error.value.status=='timeout'
    r=e.portfolios[-1]['search']
    assert r['status']=='timeout' and r['completion']=='incomplete' and not r['deterministic_work_exhausted']
    assert not e.commits


def test_failed_release_is_not_propagated_and_never_commits():
    class Bad(TaskFake):bad_release=True;dead_end=False
    e,b=engine(Bad)
    with pytest.raises(CycleStop):e.task('P7',{'robot':'Fanuc'})
    r=e.portfolios[-1]['search']
    assert not any(n['depth']>=5 for n in r['nodes'])
    assert any(v['status']=='contact_geometry_mismatch' for v in r['visits'])
    assert not e.events and not e.commits


@pytest.mark.parametrize('fail',[False,True])
def test_checkpoint_written_only_after_complete_task_and_general_evaluator_stops_at_commit(fail):
    class Fake(TaskFake):bad_release=fail
    def factory(c,l):return Fake(c,l)
    def progress(text):
        if text.startswith('ACTION P1 PASS'):raise CycleStop('diagnostic_stop_after_task','diagnostic_task_pass')
    with TemporaryDirectory(dir=ROOT/'results/case2') as name:
        path=Path(name)/'boundary.json'
        r=Case2Evaluator(variant='case2_cycle_v2',cycle_backend=factory,progress=progress,
            planning_policy=TaskFrontierPolicy(edge=MotionBudget(max_samples=5000,max_segments=1000),
                portfolio=WorkPortfolioBudget(replay_reserve_s=0.,replay_reserve_samples=0)),checkpoint_path=path,
            task_budget=MotionBudget(max_samples=10000,max_segments=2000),
            candidate_budget=CandidateBudget(max_samples=10000,max_segments=2000)).evaluate(candidate())
        assert r.get('error') is None,r
        if fail:
            assert not path.exists() and not r['inventory_transitions']
        else:
            assert path.exists() and r['evaluation_status']=='diagnostic_task_pass',r['failure_reasons']
            assert r['checkpoint']['next_action_index']==1 and len(r['inventory_transitions'])==1


def test_previous_policy_default_unchanged():
    assert WorkPortfolioPolicy().version=='case2_branch_work_portfolio_v2'


def test_phase_work_and_wall_are_not_reset_by_visiting_other_phases():
    e,b=engine();parent=e.ledger
    a=PhaseLedger(parent,MotionBudget(max_wall_time_s=2.,max_samples=2),'grasp')
    other=PhaseLedger(parent,MotionBudget(max_wall_time_s=100.),'pre_grasp')
    with a.active():a.charge('samples');parent.clock.advance(.8)
    with other.active():other.charge('samples');parent.clock.advance(10.)
    with a.active():a.charge('samples');parent.clock.advance(.8)
    assert a.used['samples']==2 and a.elapsed==pytest.approx(1.6)
    with a.active(),pytest.raises(CycleStop):a.charge('samples')
    with a.active(),pytest.raises(CycleStop) as error:
        parent.clock.advance(.5);a.guard()
    assert error.value.status=='timeout' and parent.total['samples']==3


def test_free_search_plan_with_colliding_replay_never_creates_frontier_state():
    class BadReplay(TaskFake):
        def check(self,state,robot,task,phase,contact=False):
            row=super().check(state,robot,task,phase,contact)
            q=state['robots'][robot]['joints_rad'][0]
            if 0.<q<.09:row['status']='collision';row['snapshot']['collision_free']=False
            return row
    e,b=engine(BadReplay)
    with pytest.raises(CycleStop):e.task('P5',{'robot':'Fanuc'})
    r=e.portfolios[-1]['search']
    assert len(r['nodes'])==1 and not e.commits
    assert any(v['search']['status']=='pass' and v['status']=='collision' for v in r['visits'])
