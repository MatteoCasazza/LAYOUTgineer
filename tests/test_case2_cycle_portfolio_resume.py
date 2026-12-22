"""General evaluator portfolio/checkpoints; fake state and clocks, no physics."""
import copy
import json
from pathlib import Path
import tempfile

import pytest

from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks.case2_cycle_checkpoint import write
from thesis.benchmarks.case2_cycle_policy import BranchPortfolioPolicy
from thesis.benchmarks.case2_cycle_v2 import CycleStop
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from test_case2_cycle_actions import candidate
from test_case2_cycle_v2 import FakeCycle

ROOT = Path(__file__).resolve().parents[1]
POLICY = BranchPortfolioPolicy(edge=MotionBudget(max_wall_time_s=120.,max_samples=1024))


class InterruptedFake(FakeCycle):
    stop_at = None
    instances = []
    def __init__(self,*a):
        super().__init__(*a); self.instances.append(self)
    def plan(self, state, robot, task, stage, target, ledger, **kw):
        if (task,stage) == self.stop_at:
            ledger.charge('samples')
            raise CycleStop('requested_interruption', 'execution_interrupted')
        return super().plan(state, robot, task, stage, target, ledger, **kw)


def evaluate(path=None, resume=False, value=None, **kw):
    return Case2Evaluator(variant='case2_cycle_v2',cycle_backend=InterruptedFake,
        planning_policy=POLICY, checkpoint_path=path, resume=resume,progress=None,
        task_budget=MotionBudget(max_wall_time_s=1000.,max_samples=5000,max_segments=128),
        candidate_budget=CandidateBudget(max_wall_time_s=10000.,max_samples=30000),**kw).evaluate(value or candidate())


@pytest.fixture
def checkpoint():
    InterruptedFake.instances=[]; InterruptedFake.stop_at=None
    with tempfile.TemporaryDirectory(prefix='cycle_resume_',dir=ROOT/'results/case2') as name:
        yield Path(name)/'checkpoint.json'
    InterruptedFake.stop_at=None


@pytest.mark.parametrize('stop_at,completed',[(('P2','pre_grasp'),1),
    ((None,'park_Fanuc_after_P5'),5),(('P6','grasp'),6)])
def test_resume_skips_completed_tasks_and_parking_and_preserves_makespan(checkpoint,stop_at,completed):
    uninterrupted=evaluate()
    assert uninterrupted['evaluation_status']=='pass',uninterrupted['failure_reasons']
    InterruptedFake.stop_at=stop_at
    first=evaluate(checkpoint)
    assert first['evaluation_status']=='execution_interrupted',first.get('error')
    saved=json.loads(checkpoint.read_text())['payload']
    assert saved['next_action_index']==completed
    assert len(saved['history']['actions'])==completed
    assert not any(p['phase']=='carried' for p in saved['state']['parts'].values())
    assert saved['identity']['planning_policy']['version']==POLICY.version
    consumed=saved['consumed']['samples']
    InterruptedFake.stop_at=None
    second=evaluate(checkpoint,resume=True)
    assert second['evaluation_status']=='pass',second.get('error') or second['failure_reasons']
    assert second['makespan_s']==uninterrupted['makespan_s']
    assert second['state']==uninterrupted['state']
    assert len(second['inventory_transitions'])==7 and len(second['connections'])==45
    assert len(second['branch_portfolios'])==45
    resumed=InterruptedFake.instances[-1]
    assert resumed.initial_calls==0
    done={a['task'] for a in candidate()['schedule']['actions'][:completed] if a['kind']=='task'}
    assert not any(task in done for _,_,task,_ in resumed.plans)
    done_parking={a['id'] for a in candidate()['schedule']['actions'][:completed] if a['kind']=='parking'}
    assert not any(stage in done_parking for _,_,_,stage in resumed.plans)
    assert second['computation']['samples']>consumed
    assert second['resumed_from_action_index']==completed


def test_resume_after_final_parking_dispatches_no_completed_operation(checkpoint):
    first=evaluate(checkpoint)
    assert first['evaluation_status']=='pass'
    second=evaluate(checkpoint,resume=True)
    assert second['evaluation_status']=='pass',second['failure_reasons']
    assert not InterruptedFake.instances[-1].plans
    assert second['state']==first['state']
    assert second['computation']['samples']==first['computation']['samples']+2


@pytest.mark.parametrize('mutation',['hash','seed','policy','inventory','budget','runtime'])
def test_incompatible_or_corrupt_resume_rejected_before_scene(checkpoint,mutation):
    InterruptedFake.stop_at=('P2','pre_grasp');evaluate(checkpoint)
    envelope=json.loads(checkpoint.read_text());payload=envelope['payload']
    if mutation=='hash': envelope['sha256']='0'*64
    elif mutation=='inventory':payload['state']['inventory']['P2']='installed_goal'
    elif mutation=='runtime':payload['identity']['runtime_sha256']['other']='bad'
    elif mutation=='seed':payload['identity']['seed']=8
    elif mutation=='policy':payload['identity']['planning_policy']['version']='unknown'
    elif mutation=='budget':payload['identity']['budgets']['candidate']['max_samples']+=1
    if mutation!='hash':envelope['sha256']=fingerprint(payload)
    checkpoint.write_text(json.dumps(envelope))
    before=checkpoint.read_bytes();n=len(InterruptedFake.instances)
    result=evaluate(checkpoint,resume=True)
    assert result['evaluation_status']=='configuration_error',result.get('error')
    assert len(InterruptedFake.instances)==n
    assert checkpoint.read_bytes()==before


def test_changed_candidate_and_overwrite_rejected(checkpoint):
    InterruptedFake.stop_at=('P2','pre_grasp');evaluate(checkpoint)
    result=evaluate(checkpoint)
    assert result['evaluation_status']=='configuration_error'
    c=candidate();c['layout']['source_P1']['x']+=.002
    result=evaluate(checkpoint,resume=True,value=c)
    assert result['evaluation_status']=='configuration_error'


def test_atomic_write_failure_keeps_previous_checkpoint(checkpoint):
    write(checkpoint,{'verified':1})
    before=checkpoint.read_bytes()
    with pytest.raises(ValueError):write(checkpoint,{'bad':float('nan')})
    assert checkpoint.read_bytes()==before
    assert not list(checkpoint.parent.glob('*.tmp'))


def test_edge_only_general_diagnostic_never_starts_grasp(checkpoint):
    result=evaluate(stop_after_edge=('P1','pre_grasp'))
    assert result['evaluation_status']=='diagnostic_edge_pass'
    assert len(result['connections'])==1 and len(result['branch_portfolios'])==1
    assert not result['events'] and not result['inventory_transitions']
    assert result['inventory']['P1']=='source' and result['makespan_s'] is None


def test_policy_does_not_enable_reference_or_case1_options():
    with pytest.raises(ValueError):Case2Evaluator(planning_policy=POLICY)
    result=Case2Evaluator(variant='case2_cycle_v2',planning_policy=POLICY,
        trajectory_reference={'path':'forbidden','sha256':'bad'},progress=None).evaluate(candidate())
    assert result['evaluation_status']=='configuration_error'


def test_general_task_fallback_covers_second_branch_and_restores_cad_budget_view():
    from types import SimpleNamespace
    class TwoBranches(FakeCycle):
        def __init__(self,*a):
            super().__init__(*a)
            self.resolver=SimpleNamespace(ledger=self.ledger, stats=lambda:{}, ambiguities=[], cache={})
        def candidates(self,state,robot,task,stage,ledger):
            options=super().candidates(state,robot,task,stage,ledger)
            if task=='P1' and stage=='pre_grasp':
                second=copy.deepcopy(options[0]);second['joints_rad'][0]+=.01
                return [options[0],second]
            return options
        def plan(self,state,robot,task,stage,target,ledger,**kw):
            assert self.ledger is ledger and self.resolver.ledger is ledger
            if task=='P1' and stage=='pre_grasp' and target[0]==.01:
                for _ in range(129):ledger.charge('samples')
            return super().plan(state,robot,task,stage,target,ledger,**kw)
    result=Case2Evaluator(variant='case2_cycle_v2',cycle_backend=TwoBranches,
        planning_policy=POLICY,progress=None,
        task_budget=MotionBudget(max_samples=5000,max_segments=128),
        candidate_budget=CandidateBudget(max_samples=30000)).evaluate(candidate())
    assert result['evaluation_status']=='pass',result.get('error') or result['failure_reasons']
    assert len(result['branch_portfolios'])==45
    first=result['branch_portfolios'][0]['search']
    assert first['branches_tried']==2 and first['selected_branch_rank']==2
    assert first['visits'][0]['reason']=='branch_slice_max_samples'
    assert first['visits'][0]['cost']['samples']==128
