"""One nominal P1 task, cold start, then boundary-only resume if completed."""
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
from thesis.benchmarks.case2_cycle_policy import BranchPortfolioPolicy, PortfolioCycleEngine
from thesis.benchmarks.case2_cycle_v2 import CycleEngine, CycleStop
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget

EDGE=MotionBudget(max_wall_time_s=120.,max_samples=4096,max_segments=512,
    max_ik_trials=156,max_trials_per_endpoint=26,max_cad_verifications=128)
TASK=MotionBudget(max_wall_time_s=600.,max_samples=24576,max_segments=3072,
    max_ik_trials=156,max_trials_per_endpoint=26,max_cad_verifications=768)
TOTAL=CandidateBudget(max_wall_time_s=600.,max_samples=30000,max_segments=4096,
    max_ik_trials=312,max_cad_verifications=1024)


def run(directory, *, verify_resume=True):
    directory=Path(directory).resolve()
    if directory.exists() or not directory.is_relative_to(ROOT/'results/case2'):
        raise ValueError('New local output directory required')
    candidate=json.loads(NOMINAL.read_text(encoding='utf-8'))
    if fingerprint(candidate)!='5740d39ed59814c6f584ed72b28d3ee27e1688635ace2fe5537ebff9d7d8a19b':
        raise ValueError('Nominal candidate identity changed')
    directory.mkdir(parents=True)
    journal=Journal(directory);policy=BranchPortfolioPolicy(edge=EDGE)
    phase='cold_start';timings=[];replay_times={};ik_times={};events=[]
    checkpoint=directory/'boundary.json'
    manifest={'schema':'case2_portfolio_P1_complete_diagnostic_v1','seed':7,
        'candidate_sha256':fingerprint(candidate),'planning_policy':policy.descriptor(),
        'edge_budget':asdict(EDGE),'task_budget':asdict(TASK),'candidate_budget':asdict(TOTAL),
        'scope':'P1 only through release, retreat and inventory commit; no HOME return or P2 dispatch',
        'reference_proposals':None,'cold_start_checkpoint_restore':False,
        'resume_if_P1_complete':('restore/check boundary, stop before P2 dispatch; no fresh IK or planning'
                                 if verify_resume else False)}
    atomic_json(directory/'manifest.json',manifest)

    def progress(message):
        # General evaluator saves the completed-action checkpoint BEFORE this emit.
        if phase=='resume' and message.startswith('ACTION P2 START'):
            journal.write('resume_boundary_verified_before_P2_dispatch')
            raise CycleStop('diagnostic_resume_boundary_verified','diagnostic_resume_pass')
        journal.progress(message)
        if message.startswith('ACTION P1 PASS'):
            raise CycleStop('diagnostic_P1_complete','diagnostic_task_pass')

    class ObservedSession(GeneralCycleSession):
        planning=False
        def __init__(self,*a,**kw):
            super().__init__(*a,**kw);journal.ledger=self.ledger
            self.ledger.heartbeat=lambda _:journal.write('heartbeat',phase=phase)
        def initial_state(self):
            journal.counts['initial_state_calls']+=1
            state=super().initial_state();journal.last_state=copy.deepcopy(state)
            return state
        def candidates(self,state,robot,task,stage,ledger):
            if phase=='resume':raise AssertionError('Resume must not call IK')
            journal.counts['endpoint_calls']+=1;started=time.perf_counter()
            rows=super().candidates(state,robot,task,stage,ledger)
            ik_times[stage]=time.perf_counter()-started
            journal.counts['IK_rows']=ledger.total['ik_trials']
            journal.write('fresh_IK_done',task=task,stage=stage,candidates=rows,wall_s=ik_times[stage])
            return rows
        def plan(self,*a,**kw):
            if phase=='resume':raise AssertionError('Resume must not search a path')
            journal.counts['path_search_calls']+=1;self.planning=True
            try:return super().plan(*a,**kw)
            finally:self.planning=False
        def check(self,state,robot,task,query_phase,contact=False):
            row=super().check(state,robot,task,query_phase,contact)
            if row['status']!='pass':
                journal.write('rejected_sample',phase=phase,task=task,query_phase=query_phase,
                    search_probe=self.planning,status=row['status'],joints_rad=state['robots'][robot]['joints_rad'],
                    unexpected=row['snapshot']['collisions']['unexpected'])
            return row

    class ObservedEngine(PortfolioCycleEngine):
        def __init__(self,*a,**kw):
            super().__init__(*a,**kw);journal.engine=self
        def _options(self,robot,task,stage,candidates,direct_only=False):
            if phase=='resume':raise AssertionError('Resume must not execute an edge')
            t0=self.state['time_s'];passed=False
            try:
                row=super()._options(robot,task,stage,candidates,direct_only)
                passed=True;return row
            finally:
                report=self.portfolios[-1]['search'] if self.portfolios else {}
                row={'stage':stage,'status':'pass' if passed else 'stopped',
                    'edge_cost_through_motion':self.ledger.edge_cost(),
                    'IK_wall_s':ik_times.get(stage),'search_wall_s':report.get('wall_time_s'),
                    'replay_wall_s':replay_times.get(stage),'simulated_motion_s':self.state['time_s']-t0,
                    'branches_tried':report.get('branches_tried'),'visits':report.get('visit_count'),
                    'search_checks':sum(v.get('cost',{}).get('samples',0) for v in report.get('visits',[])),
                    'selected_branch_rank':report.get('selected_branch_rank'),'search_reason':report.get('reason'),
                    'first_witness':next((v['plan'].get('evidence',{}).get('first_collision_witness')
                        for v in report.get('visits',[]) if v.get('plan',{}).get('evidence',{}).get('first_collision_witness')),None)}
                timings.append(row)
                journal.snapshot(self,'edge_finished',task=task,stage=stage,summary=row)
                atomic_json(directory/('edge_'+stage+'.json'),{'summary':row,'portfolio':report,'state':self.state})
        def event(self,task,robot,event):
            started=time.perf_counter()
            row=super().event(task,robot,event)
            events.append({'event':event,'wall_s':time.perf_counter()-started,'duration_s':row['duration_s']})
            journal.snapshot(self,'event_pass',task=task,event=event)
            return row

    original_connect=CycleEngine.connect
    def timed_connect(engine,robot,task,stage,target,**kw):
        if phase=='resume':raise AssertionError('Resume must not replay an edge')
        started=time.perf_counter()
        try:return original_connect(engine,robot,task,stage,target,**kw)
        finally:replay_times[stage]=time.perf_counter()-started

    def read_guard(original):
        def read(path,*a,**kw):
            if path.resolve().is_relative_to(ROOT/'results'):
                if phase=='resume' and path.resolve()==checkpoint:return original(path,*a,**kw)
                journal.counts['archive_read_attempts']+=1
                raise AssertionError('No reference/archive reads in fresh P1 diagnostic')
            return original(path,*a,**kw)
        return read

    import pybullet as bullet
    original_ik=bullet.calculateInverseKinematics
    def native_ik(*a,**kw):
        if phase=='resume':raise AssertionError('Resume must not invoke native IK')
        journal.counts['native_IK_calls']+=1
        return original_ik(*a,**kw)
    previous=signal.getsignal(signal.SIGINT)
    signal.signal(signal.SIGINT,lambda *_:setattr(journal,'interrupted',True))
    result=None;resumed=None;started=time.perf_counter()
    try:
        with patch('thesis.benchmarks.case2_cycle_general_pybullet.GeneralCycleSession',ObservedSession), \
             patch('thesis.benchmarks.case2_cycle_policy.PortfolioCycleEngine',ObservedEngine), \
             patch.object(CycleEngine,'connect',timed_connect), \
             patch.object(Path,'read_text',read_guard(Path.read_text)), \
             patch.object(Path,'read_bytes',read_guard(Path.read_bytes)), \
             patch.object(bullet,'calculateInverseKinematics',native_ik):
            def evaluate(resume=False):
                return Case2Evaluator(variant='case2_cycle_v2',planning_policy=policy,
                    task_budget=TASK,candidate_budget=TOTAL,seed=7,progress=progress,
                    checkpoint_path=checkpoint,resume=resume,stop_requested=journal.stopped).evaluate(candidate)
            result=evaluate()
            result.update(runner_wall_s=time.perf_counter()-started,edge_timings=timings,event_timings=events,
                          cold_start_counts=copy.deepcopy(journal.counts))
            atomic_json(directory/'result.json',result)
            complete=result['evaluation_status']=='diagnostic_task_pass'
            if complete:
                assert len(result['inventory_transitions'])==1 and result['inventory_transitions'][0]['task']=='P1'
                assert result['inventory']['P1']=='installed_goal' and result['state']['robots']['Fanuc']['stage']=='retreat_place'
            if complete and verify_resume:
                phase='resume';before_counts=copy.deepcopy(journal.counts)
                resume_started=time.perf_counter();resumed=evaluate(resume=True)
                resumed['resume_runner_wall_s']=time.perf_counter()-resume_started
                resumed['new_calls']={k:journal.counts[k]-v for k,v in before_counts.items()}
                assert resumed['evaluation_status']=='diagnostic_resume_pass',resumed.get('failure_reasons')
                assert resumed['state']==result['state'] and len(resumed['inventory_transitions'])==1
                assert len(resumed['connections'])==len(result['connections'])==6
                assert all(v==0 for v in resumed['new_calls'].values())
                atomic_json(directory/'resume_result.json',resumed)
    finally:
        signal.signal(signal.SIGINT,previous)
    summary={'schema':manifest['schema'],'evaluation_status':result['evaluation_status'],
        'failure_reasons':result['failure_reasons'],'error':result.get('error'),
        'computation':result['computation'],'runner_wall_s':result['runner_wall_s'],
        'edge_timings':timings,'event_timings':events,'cold_start_counts':result['cold_start_counts'],
        'budget_stops':result.get('budget_stops'),'inventory':result['inventory'],
        'inventory_commit_count':len(result['inventory_transitions']),'simulated_P1_time_s':result['state']['time_s'],
        'checkpoint':result.get('checkpoint'),'CAD':result.get('CAD'),'CAD_timeouts':result.get('CAD_timeouts'),
        'resume':None if resumed is None else {'status':resumed['evaluation_status'],
            'resumed_from_action_index':resumed.get('resumed_from_action_index'),
            'wall_s':resumed['resume_runner_wall_s'],'new_calls':resumed['new_calls'],
            'new_checks':resumed['computation']['samples']-result['computation']['samples']}}
    atomic_json(directory/'summary.json',summary)
    journal.last_state=result['state'];journal.write('finished',status=result['evaluation_status'],resume=summary['resume'])
    print(json.dumps({k:v for k,v in summary.items() if k!='edge_timings'},indent=2),flush=True)
    return result,resumed


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory',type=Path,
        default=ROOT/'results/case2/cold_start/general_portfolio_P1_complete_seed7_edge120_total600')
    run(parser.parse_args().directory)
