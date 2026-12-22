"""One DIRECT cold start, seed 7, HOME->grasp P1, before tool closure; 240 s total."""
import argparse
import copy
from dataclasses import asdict
import json
from pathlib import Path
import signal
import sys
import time
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src'))
sys.path.insert(0,str(Path(__file__).resolve().parent))
from run_case2_nominal_cold_start import Journal, atomic_json, NOMINAL
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
from thesis.benchmarks.case2_cycle_policy import GraspFrontierPolicy
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget


def run(directory):
    directory=Path(directory).resolve()
    if directory.exists() or not directory.is_relative_to(ROOT/'results/case2'):
        raise ValueError('New local output directory required')
    candidate=json.loads(NOMINAL.read_text(encoding='utf-8'))
    if fingerprint(candidate)!='5740d39ed59814c6f584ed72b28d3ee27e1688635ace2fe5537ebff9d7d8a19b':
        raise ValueError('Nominal identity changed')
    directory.mkdir(parents=True)
    journal=Journal(directory)
    scope=MotionBudget(max_wall_time_s=240.,max_samples=12000,max_segments=2048,
        max_ik_trials=2000,max_trials_per_endpoint=26,max_cad_verifications=128)
    total=CandidateBudget(max_wall_time_s=240.,max_samples=12000,max_segments=2048,
        max_ik_trials=2000,max_cad_verifications=128)
    policy=GraspFrontierPolicy(edge=scope)
    manifest={'schema':'case2_P1_grasp_frontier_cold_start_v1','seed':7,
        'candidate_sha256':fingerprint(candidate),'policy':policy.descriptor(),
        'chain_and_task_budget':asdict(scope),'candidate_budget':asdict(total),
        'scope':'only HOME->pre_grasp->grasp P1 and replay; stop BEFORE tool closure',
        'trajectory_reference':None,'resume':False,'physical_attempts':1,'automatic_retries':0}
    atomic_json(directory/'manifest.json',manifest)
    class ObservedSession(GeneralCycleSession):
        def __init__(self,*a,**kw):
            super().__init__(*a,**kw);journal.ledger=self.ledger
            self.ledger.heartbeat=lambda _:journal.write('heartbeat')
        def initial_state(self):
            journal.counts['initial_state_calls']+=1
            state=super().initial_state();journal.last_state=copy.deepcopy(state);return state
        def candidates(self,state,robot,task,stage,ledger):
            assert task=='P1' and stage in ('pre_grasp','grasp')
            journal.counts['endpoint_calls']+=1;t=time.perf_counter()
            rows=super().candidates(state,robot,task,stage,ledger)
            journal.counts['IK_rows']=ledger.total['ik_trials']
            journal.write('fresh_IK_done',task=task,stage=stage,candidates=rows,
                          parent_joints_rad=state['robots'][robot]['joints_rad'],wall_s=time.perf_counter()-t)
            return rows
        def plan(self,*a,**kw):
            journal.counts['path_search_calls']+=1
            return super().plan(*a,**kw)
        def tool_event(self,*a,**kw):
            raise AssertionError('Diagnostic must stop before any tool event')
    def read_guard(original):
        def read(path,*a,**kw):
            if path.resolve().is_relative_to(ROOT/'results'):
                journal.counts['archive_read_attempts']+=1
                raise AssertionError('No archived checkpoints or trajectories in cold start')
            return original(path,*a,**kw)
        return read
    import pybullet as bullet
    original_ik=bullet.calculateInverseKinematics
    def native_ik(*a,**kw):
        journal.counts['native_IK_calls']+=1
        return original_ik(*a,**kw)
    previous=signal.getsignal(signal.SIGINT)
    signal.signal(signal.SIGINT,lambda *_:setattr(journal,'interrupted',True))
    t=time.perf_counter()
    try:
        with patch('thesis.benchmarks.case2_cycle_general_pybullet.GeneralCycleSession',ObservedSession), \
             patch.object(Path,'read_text',read_guard(Path.read_text)), \
             patch.object(Path,'read_bytes',read_guard(Path.read_bytes)), \
             patch.object(bullet,'calculateInverseKinematics',native_ik):
            result=Case2Evaluator(variant='case2_cycle_v2',planning_policy=policy,
                task_budget=scope,candidate_budget=total,seed=7,progress=journal.progress,
                checkpoint_path=directory/'boundary.json',stop_requested=journal.stopped,
                stop_after_edge=('P1','grasp')).evaluate(candidate)
    finally:signal.signal(signal.SIGINT,previous)
    result.update(diagnostic_manifest=manifest,runner_wall_time_s=time.perf_counter()-t,
                  cold_start_counts=journal.counts)
    assert not result['events'] and not result['inventory_transitions']
    assert result['inventory']['P1']=='source' and not result['state']['robots']['Fanuc']['tool_closed']
    assert journal.counts['archive_read_attempts']==0
    atomic_json(directory/'result.json',result)
    frontiers=result.get('branch_portfolios',[])
    search=frontiers[0]['search'] if frontiers else {}
    summary={k:result.get(k) for k in ('evaluation_status','completion','failure_reasons','error',
        'computation','runner_wall_time_s','cold_start_counts','inventory','checkpoint','CAD','CAD_timeouts')}
    summary['frontier']={k:v for k,v in search.items() if k not in ('parents','visits','selected_plans')}
    summary['parents']=[{k:v for k,v in p.items() if k not in ('incoming','outgoing','grasp_candidates')}
        | {'incoming_pass':p['incoming'] is not None,'outgoing_pass':p['outgoing'] is not None,
           'grasp_candidate_count':len(p['grasp_candidates'])} for p in search.get('parents',[])]
    summary['visits']=[{k:v for k,v in v.items() if k!='plan'} |
        {'first_witness':v.get('plan',{}).get('evidence',{}).get('first_collision_witness')}
        for v in search.get('visits',[])]
    summary['selected_trajectories']=None if search.get('selected_plans') is None else [
        {'stage':stage,'legs':[{'joints_rad':[s['joints_rad'] for s in leg['samples']],
                             'sample_count':len(leg['samples'])} for leg in plan['legs']]}
        for stage,plan in zip(('pre_grasp','grasp'),search['selected_plans'])]
    atomic_json(directory/'summary.json',summary)
    journal.last_state=result['state'];journal.write('finished',status=result['evaluation_status'])
    print(json.dumps({k:v for k,v in summary.items() if k not in ('parents','visits','selected_trajectories')},indent=2),flush=True)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory',type=Path,
        default=ROOT/'results/case2/cold_start/grasp_frontier_P1_seed7_total240')
    run(parser.parse_args().directory)
