"""Exactly one cold-start P1 task with generic task frontier, seed 7, 120/600 s."""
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
from thesis.benchmarks.case2_cycle_policy import TaskFrontierPolicy
from thesis.benchmarks.case2_cycle_v2 import CycleStop
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget


def run(directory):
    directory=Path(directory).resolve()
    if directory.exists() or not directory.is_relative_to(ROOT/'results/case2'):
        raise ValueError('New local results directory required')
    candidate=json.loads(NOMINAL.read_text(encoding='utf-8'))
    if fingerprint(candidate)!='5740d39ed59814c6f584ed72b28d3ee27e1688635ace2fe5537ebff9d7d8a19b':
        raise ValueError('Nominal candidate identity changed')
    directory.mkdir(parents=True);journal=Journal(directory)
    edge=MotionBudget(max_wall_time_s=120.,max_samples=6000,max_segments=512,
        max_ik_trials=2000,max_trials_per_endpoint=26,max_cad_verifications=128)
    task=MotionBudget(max_wall_time_s=600.,max_samples=40000,max_segments=4096,
        max_ik_trials=4000,max_trials_per_endpoint=26,max_cad_verifications=512)
    total=CandidateBudget(max_wall_time_s=600.,max_samples=40000,max_segments=4096,
        max_ik_trials=4000,max_cad_verifications=512)
    policy=TaskFrontierPolicy(edge=edge)
    manifest={'schema':'case2_task_frontier_P1_cold_start_v1','seed':7,
        'candidate_sha256':fingerprint(candidate),'policy':policy.descriptor(),
        'edge_budget':asdict(edge),'task_budget':asdict(task),'candidate_budget':asdict(total),
        'scope':'P1 only through verified release, retreat and single inventory commit; no P2',
        'trajectory_reference':None,'resume':False,'physical_evaluations':1,'automatic_retries':0,
        'checkpoint_policy':'write only after completed task; no initial or partial task checkpoint'}
    atomic_json(directory/'manifest.json',manifest)
    def progress(message):
        journal.progress(message)
        if message.startswith('ACTION P1 PASS'):
            raise CycleStop('diagnostic_task_complete_after_retreat','diagnostic_task_pass')
    class ObservedSession(GeneralCycleSession):
        def __init__(self,*a,**kw):
            super().__init__(*a,**kw);journal.ledger=self.ledger
            self.ledger.heartbeat=lambda _:journal.write('heartbeat')
        def initial_state(self):
            journal.counts['initial_state_calls']+=1
            state=super().initial_state();journal.last_state=copy.deepcopy(state);return state
        def candidates(self,state,robot,pid,stage,ledger):
            assert pid=='P1'
            journal.counts['endpoint_calls']+=1;t=time.perf_counter()
            rows=super().candidates(state,robot,pid,stage,ledger)
            journal.counts['IK_rows']=ledger.total['ik_trials']
            journal.write('fresh_IK_done',task=pid,stage=stage,candidates=rows,
                          incoming_state=state,wall_s=time.perf_counter()-t)
            return rows
        def plan(self,*a,**kw):
            journal.counts['path_search_calls']+=1;return super().plan(*a,**kw)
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
        journal.counts['native_IK_calls']+=1;return original_ik(*a,**kw)
    previous=signal.getsignal(signal.SIGINT)
    signal.signal(signal.SIGINT,lambda *_:setattr(journal,'interrupted',True))
    started=time.perf_counter()
    try:
        with patch('thesis.benchmarks.case2_cycle_general_pybullet.GeneralCycleSession',ObservedSession), \
             patch.object(Path,'read_text',read_guard(Path.read_text)), \
             patch.object(Path,'read_bytes',read_guard(Path.read_bytes)), \
             patch.object(bullet,'calculateInverseKinematics',native_ik):
            result=Case2Evaluator(variant='case2_cycle_v2',planning_policy=policy,
                task_budget=task,candidate_budget=total,seed=7,progress=progress,
                checkpoint_path=directory/'boundary.json',stop_requested=journal.stopped).evaluate(candidate)
    finally:signal.signal(signal.SIGINT,previous)
    result.update(diagnostic_manifest=manifest,runner_wall_time_s=time.perf_counter()-started,
                  cold_start_counts=journal.counts)
    atomic_json(directory/'result.json',result)
    search=(result.get('branch_portfolios') or [{}])[0].get('search',{})
    summary={k:result.get(k) for k in ('evaluation_status','completion','failure_reasons','error',
        'computation','runner_wall_time_s','cold_start_counts','inventory','checkpoint','CAD','CAD_timeouts')}
    summary['frontier']={k:v for k,v in search.items() if k not in ('nodes','visits')}
    summary['nodes']=[{k:v for k,v in n.items() if k not in ('path','candidate_options','backend_state')} |
        {'candidate_count':len(n['candidate_options'] or [])} for n in search.get('nodes',[])]
    summary['visits']=[{k:v for k,v in row.items() if k not in ('search','replay','event','endpoint')} |
        {'first_witness':row.get('search',{}).get('evidence',{}).get('first_collision_witness') if row.get('search') else None,
         'endpoint':row.get('endpoint'),'witness':row.get('witness')} for row in search.get('visits',[])]
    summary['selected_paths']=[{'stage':c['to'],'from_joints_rad':c['from_joints_rad'],
        'waypoints_rad':[l['samples'][-1]['joints_rad'] for l in c['search']['legs']],
        'samples_per_leg':[len(l['samples']) for l in c['search']['legs']],
        'duration_s':sum(l['estimated_motion_time_s'] for l in c['replay'])} for c in result['connections']]
    summary['simulated_task_duration_s']=result['state']['time_s']
    summary['inventory_commit_count']=len(result['inventory_transitions'])
    if result['evaluation_status']=='diagnostic_task_pass':
        assert len(result['inventory_transitions'])==1 and result['inventory']['P1']=='installed_goal'
        assert result['state']['robots']['Fanuc']['stage']=='retreat_place'
    else:assert not (directory/'boundary.json').exists()
    assert journal.counts['archive_read_attempts']==0
    atomic_json(directory/'summary.json',summary)
    journal.last_state=result.get('state');journal.write('finished',status=result['evaluation_status'])
    print(json.dumps({k:v for k,v in summary.items() if k not in ('nodes','visits','selected_paths')},indent=2),flush=True)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory',type=Path,
        default=ROOT/'results/case2/cold_start/task_frontier_P1_seed7_edge120_total600')
    run(parser.parse_args().directory)
