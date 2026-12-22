"""Only P1 HOME->pre-grasp through the general evaluator's opt-in policy."""
import argparse
import copy
from dataclasses import asdict
import json
from pathlib import Path
import signal
import sys
import time
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src'))
sys.path.insert(0,str(Path(__file__).resolve().parent))
from run_case2_nominal_cold_start import Journal, atomic_json, NOMINAL
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
from thesis.benchmarks.case2_cycle_policy import BranchPortfolioPolicy
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget


def run(directory):
    directory=Path(directory).resolve()
    if directory.exists() or not directory.is_relative_to(ROOT/'results/case2'):
        raise ValueError('New local output directory required')
    candidate=json.loads(NOMINAL.read_text(encoding='utf-8'))
    directory.mkdir(parents=True)
    journal=Journal(directory)
    edge=MotionBudget(max_wall_time_s=120.,max_samples=4096,max_segments=512,
        max_ik_trials=156,max_trials_per_endpoint=26,max_cad_verifications=128)
    total=CandidateBudget(max_wall_time_s=120.,max_samples=4096,max_segments=512,
        max_ik_trials=156,max_cad_verifications=128)
    policy=BranchPortfolioPolicy(edge=edge)
    manifest={'schema':'case2_general_portfolio_P1_diagnostic_v1','seed':7,
        'candidate_sha256':fingerprint(candidate),'policy':policy.descriptor(),
        'task_budget':asdict(edge),'candidate_budget':asdict(total),
        'scope':'only fresh P1 HOME->pre_grasp; no grasp or subsequent edge',
        'trajectory_reference':None,'resume':False,'checkpoint':'boundary.json'}
    atomic_json(directory/'manifest.json',manifest)

    class ObservedSession(GeneralCycleSession):
        def __init__(self,*a,**kw):
            super().__init__(*a,**kw);journal.ledger=self.ledger
        def initial_state(self):
            journal.counts['initial_state_calls']+=1
            state=super().initial_state();journal.last_state=copy.deepcopy(state)
            return state
        def candidates(self,*a,**kw):
            journal.counts['endpoint_calls']+=1
            rows=super().candidates(*a,**kw)
            journal.counts['IK_rows']=self.ledger.total['ik_trials']
            journal.write('fresh_IK_done',candidate_count=len(rows),candidates=rows)
            return rows
        def plan(self,*a,**kw):
            journal.counts['path_search_calls']+=1
            return super().plan(*a,**kw)

    def read_guard(original):
        def read(path,*a,**kw):
            if path.resolve().is_relative_to(ROOT/'results'):
                journal.counts['archive_read_attempts']+=1
                raise AssertionError('Cold start forbids archived results/checkpoints/trajectories')
            return original(path,*a,**kw)
        return read
    import pybullet as bullet
    original_ik=bullet.calculateInverseKinematics
    def native_ik(*a,**kw):
        journal.counts['native_IK_calls']+=1
        return original_ik(*a,**kw)
    previous=signal.getsignal(signal.SIGINT)
    signal.signal(signal.SIGINT,lambda *_:setattr(journal,'interrupted',True))
    started=time.perf_counter()
    try:
        with patch('thesis.benchmarks.case2_cycle_general_pybullet.GeneralCycleSession',ObservedSession), \
             patch.object(Path,'read_text',read_guard(Path.read_text)), \
             patch.object(Path,'read_bytes',read_guard(Path.read_bytes)), \
             patch.object(bullet,'calculateInverseKinematics',native_ik):
            result=Case2Evaluator(variant='case2_cycle_v2',planning_policy=policy,
                task_budget=edge,candidate_budget=total,seed=7,progress=journal.progress,
                checkpoint_path=directory/'boundary.json',stop_requested=journal.stopped,
                stop_after_edge=('P1','pre_grasp')).evaluate(candidate)
    finally:
        signal.signal(signal.SIGINT,previous)
    result.update(diagnostic_manifest=manifest,runner_wall_time_s=time.perf_counter()-started,
                  cold_start_counts=journal.counts)
    atomic_json(directory/'result.json',result)
    summary={k:result.get(k) for k in ('evaluation_status','failure_reasons','error','computation',
        'runner_wall_time_s','cold_start_counts','inventory','checkpoint','budget_stops','makespan_s')}
    summary['portfolios']=[{**{k:v for k,v in e.items() if k!='search'},
        'search':{k:v for k,v in e['search'].items() if k not in ('branches','selected_plan','visits')},
        'visits':[{k:v for k,v in row.items() if k!='plan'} for row in e['search']['visits']]}
        for e in result.get('branch_portfolios',[])]
    atomic_json(directory/'summary.json',summary)
    journal.last_state=result.get('state');journal.write('finished',summary=summary)
    print(json.dumps(summary,indent=2),flush=True)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory',type=Path,
        default=ROOT/'results/case2/cold_start/general_portfolio_P1_seed7_budget120')
    run(parser.parse_args().directory)
