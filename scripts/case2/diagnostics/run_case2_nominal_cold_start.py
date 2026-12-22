"""One nominal cold start through Case2Evaluator with durable progress and cancel."""
import argparse
import copy
from dataclasses import asdict
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src'))
from thesis.benchmarks.case2_cycle_v2 import CycleEngine, CycleStop
from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
from thesis.benchmarks.case2_edge_budget import EdgeCycleBudget
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_cycle_candidate import fingerprint, validate
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget

EDGE = MotionBudget(max_wall_time_s=120., max_samples=4096, max_segments=512,
                    max_ik_trials=156,max_trials_per_endpoint=26,max_cad_verifications=128)
TASK = MotionBudget(max_wall_time_s=720., max_samples=24576,max_segments=3072,
                    max_ik_trials=936,max_trials_per_endpoint=26,max_cad_verifications=768)
TOTAL = CandidateBudget(max_wall_time_s=1800.,max_samples=60000,max_segments=8192,
                        max_ik_trials=2048,max_cad_verifications=1024)
NOMINAL = ROOT/'src/thesis/configs/case2_cycle_nominal_candidate_v2.json'


def atomic_json(path, data):
    path = Path(path); temporary = path.with_suffix(path.suffix+'.tmp')
    with temporary.open('w',encoding='utf-8') as stream:
        json.dump(data,stream,separators=(',',':'),allow_nan=False)
        stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
    os.replace(temporary,path)


class Journal:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.cancel_path = self.directory/'CANCEL'
        self.interrupted = False
        self.last_state, self.last_progress = None, None
        self.ledger, self.engine = None, None
        self.counts = {'initial_state_calls':0,'endpoint_calls':0,'IK_rows':0,
                       'native_IK_calls':0,'path_search_calls':0,'archive_read_attempts':0,'reference_calls':0}

    def stopped(self): return self.interrupted or self.cancel_path.exists()

    def write(self, event, /, **details):
        """Append an event with optional planner edge metadata.

        The positional event is distinct from an operation's legacy ``kind``.
        A replay ledger only needs report(); edge telemetry is optional.
        """
        if 'kind' in details:
            operation_kind = details.pop('kind')
            if 'operation_kind' in details and details['operation_kind'] != operation_kind:
                raise ValueError('conflicting_operation_kind')
            details['operation_kind'] = operation_kind
        row = {'utc':datetime.now(timezone.utc).isoformat(),**details,'kind':event}
        if self.ledger is not None:
            edge = getattr(self.ledger, 'current_edge', None)
            edge_cost = getattr(self.ledger, 'edge_cost', None)
            row.update(cost=self.ledger.report(),scope=getattr(self.ledger, 'name', None),
                       edge=edge['name'] if edge is not None else None,
                       edge_cost=edge_cost() if callable(edge_cost) else None)
        status = {'last_progress':row,'counts':self.counts,
            'cancel_file':str(self.cancel_path),'last_verified_state':self.last_state,
            'state_semantics':'engine executed state, never an IK/search probe'}
        # Reject invalid event/state data before appending any journal bytes.
        encoded = json.dumps(row,separators=(',',':'),allow_nan=False)+'\n'
        json.dumps(status,allow_nan=False)
        with (self.directory/'progress.jsonl').open('a',encoding='utf-8') as stream:
            stream.write(encoded)
            stream.flush(); os.fsync(stream.fileno())
        atomic_json(self.directory/'status.json',status)
        # A status-write failure leaves the prior in-memory progress intact;
        # the durable JSONL event remains available and a later write recovers.
        self.last_progress = row

    def progress(self, text):
        print(text,flush=True)
        self.write('progress',message=text)

    def snapshot(self, engine, kind, **details):
        self.last_state = copy.deepcopy(engine.state)
        self.write(kind,simulated_time_s=engine.state['time_s'],inventory=engine.state['inventory'],**details)


def classify(result, ledger):
    status = result.get('evaluation_status')
    if status == 'pass': return 'complete_sampled_simulation'
    if status == 'execution_interrupted': return 'requested_interruption'
    if result.get('error') or status == 'configuration_error': return 'integration_or_configuration_error'
    if status == 'path_search_exhausted':
        return 'budget_exhausted' if ledger.exhaustions else 'bounded_endpoint_or_path_search_exhausted'
    if status in ('collision','unresolved','geometry_unresolved','contact_geometry_mismatch'):
        return 'motion_or_geometry_rejection'
    return 'integration_contract_or_incomplete_result'


def run(directory):
    directory = Path(directory).resolve()
    if directory.exists() or not directory.is_relative_to(ROOT/'results/case2'):
        raise ValueError('New local run directory required; never overwrite a previous attempt')
    candidate = json.loads(NOMINAL.read_text());validate(candidate)
    if fingerprint(candidate) != '5740d39ed59814c6f584ed72b28d3ee27e1688635ace2fe5537ebff9d7d8a19b':
        raise ValueError('Nominal input changed')
    directory.mkdir(parents=True)
    journal = Journal(directory)
    manifest = {'schema':'case2_nominal_cold_start_v1','seed':7,'candidate':candidate,
        'candidate_sha256':fingerprint(candidate),'edge_budget':asdict(EDGE),'task_budget':asdict(TASK),
        'candidate_budget':asdict(TOTAL),'trajectory_reference':None,'checkpoint_restore':False,
        'budget_semantics':'edge begins before fresh endpoint IK; all branch attempts, replay and associated event share the edge cap',
        'interruption':'Create CANCEL in this directory or send Ctrl+C; cooperative between queries; CAD query already in flight may delay stop',
        'implementation_commit':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        'implementation_sha256':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in
            (Path(__file__),ROOT/'src/thesis/benchmarks/case2_edge_budget.py',
             ROOT/'src/thesis/benchmarks/case2_evaluator.py',ROOT/'src/thesis/benchmarks/case2_cycle_actions.py',
             ROOT/'src/thesis/benchmarks/case2_cycle_general_pybullet.py',ROOT/'src/thesis/benchmarks/case2_cycle_v2.py')}}
    atomic_json(directory/'manifest.json',manifest)
    journal.write('start',manifest=manifest)
    print(json.dumps({'run_directory':str(directory),'cancel_file':str(journal.cancel_path),
                      'edge_wall_s':EDGE.max_wall_time_s,'candidate_wall_s':TOTAL.max_wall_time_s}),flush=True)

    def budget_factory(task=None,candidate=None):
        journal.ledger = EdgeCycleBudget(task,candidate,edge=EDGE,stop_requested=journal.stopped,
                                        heartbeat=lambda ledger:journal.write('heartbeat'))
        return journal.ledger

    class ObservedEngine(CycleEngine):
        def __init__(self,*a,**kw):
            super().__init__(*a,**kw);journal.engine=self
            journal.snapshot(self,'initial_engine_state')
        def connect(self,robot,task,stage,target,**kwargs):
            try:
                row=super().connect(robot,task,stage,target,**kwargs)
                if journal.ledger.current_edge: journal.ledger.current_edge['motion_pass']=True
                journal.snapshot(self,'edge_replay_pass',robot=robot,task=task,stage=stage)
                return row
            except CycleStop as exc:
                journal.write('connection_stopped',robot=robot,task=task,stage=stage,reason=str(exc),status=exc.status)
                raise
        def event(self,task,robot,event):
            row=super().event(task,robot,event)
            if journal.ledger.current_edge: journal.ledger.current_edge['event_pass']=True
            journal.snapshot(self,'event_pass',task=task,event=event)
            return row
        def commit_task(self,task,robot):
            super().commit_task(task,robot)
            journal.snapshot(self,'inventory_commit',task=task)

    class ObservedSession(GeneralCycleSession):
        planning=False
        def __enter__(self):
            super().__enter__()
            original=self.api.candidate_solutions
            def solutions(*args,**kwargs):
                for row in original(*args,**kwargs):
                    journal.counts['IK_rows']+=1
                    yield row
            self.api.candidate_solutions=solutions
            return self
        def initial_state(self):
            journal.counts['initial_state_calls']+=1
            return super().initial_state()
        def candidates(self,state,robot,task,stage,ledger):
            ledger.begin_edge(task+':'+stage)
            journal.counts['endpoint_calls']+=1
            journal.write('endpoint_IK_start',task=task,robot=robot,stage=stage)
            rows=super().candidates(state,robot,task,stage,ledger)
            journal.write('endpoint_IK_done',task=task,stage=stage,candidate_count=len(rows),candidates=rows)
            return rows
        def plan(self,state,robot,task,stage,target,ledger,**kwargs):
            if task is None: ledger.begin_edge(stage)
            journal.counts['path_search_calls']+=1
            journal.write('search_start',task=task,robot=robot,stage=stage,target_joints_rad=target)
            self.planning=True;started=time.perf_counter()
            try:
                row=super().plan(state,robot,task,stage,target,ledger,**kwargs)
                evidence=row.get('evidence',{})
                journal.write('search_done',task=task,stage=stage,status=row['status'],reason=row.get('reason'),
                    wall_time_s=time.perf_counter()-started,computation=evidence.get('computation'),
                    attempted_edges=len(evidence.get('attempted_edges',[])))
                return row
            except CycleStop as exc:
                ledger.record_stop(exc,exc.status)
                journal.write('search_stopped',reason=str(exc),status=exc.status)
                raise
            finally:self.planning=False
        def check(self,state,robot,task,phase,contact=False):
            row=super().check(state,robot,task,phase,contact)
            if row['status']!='pass':
                journal.write('rejected_sample',search_probe=self.planning,task=task,robot=robot,phase=phase,
                    status=row['status'],joints_rad=state['robots'][robot]['joints_rad'],
                    unexpected=row['snapshot']['collisions']['unexpected'])
            return row

    import pybullet as bullet
    original_ik=bullet.calculateInverseKinematics
    def native_ik(*args,**kwargs):
        journal.counts['native_IK_calls']+=1
        return original_ik(*args,**kwargs)
    def reference_forbidden(*args,**kwargs):
        journal.counts['reference_calls']+=1
        raise AssertionError('Reference trajectories forbidden in cold start')
    def read_guard(original):
        def read(path,*args,**kwargs):
            if path.resolve().is_relative_to(ROOT/'results'):
                journal.counts['archive_read_attempts']+=1
                raise AssertionError('Archived results/checkpoints forbidden in cold start')
            return original(path,*args,**kwargs)
        return read
    old_signal=signal.getsignal(signal.SIGINT)
    def interrupt(*args):
        journal.interrupted=True
    signal.signal(signal.SIGINT,interrupt)
    started=time.perf_counter();result=None
    try:
        with patch('thesis.benchmarks.case2_cycle_actions.CycleBudget',budget_factory), \
             patch('thesis.benchmarks.case2_cycle_actions.CycleEngine',ObservedEngine), \
             patch('thesis.benchmarks.case2_cycle_general_pybullet.GeneralCycleSession',ObservedSession), \
             patch('thesis.benchmarks.case2_cycle_actions.ReferenceProposals',reference_forbidden), \
             patch.object(Path,'read_text',read_guard(Path.read_text)), \
             patch.object(Path,'read_bytes',read_guard(Path.read_bytes)), \
             patch.object(bullet,'calculateInverseKinematics',native_ik):
            result=Case2Evaluator(variant='case2_cycle_v2',seed=7,task_budget=TASK,
                candidate_budget=TOTAL,progress=journal.progress).evaluate(candidate)
    except BaseException as exc:
        result={'evaluation_status':'incomplete','error':{'type':type(exc).__name__,'message':str(exc)},
                'failure_reasons':['cold_start_runner_error'],'makespan_s':None}
    finally:
        signal.signal(signal.SIGINT,old_signal)
        if journal.ledger:
            journal.ledger.close_edge()
            result.update(edge_budget=asdict(EDGE),edge_costs=journal.ledger.edge_rows(),
                budget_stops=journal.ledger.exhaustions,stop_classification=classify(result,journal.ledger))
        result.update(cold_start_counts=journal.counts,diagnostic_wall_time_s=time.perf_counter()-started,
                      manifest=manifest,provenance_mode='fresh_from_versioned_candidate_no_archives')
        if journal.engine:
            result.update(state=journal.engine.state,connections=journal.engine.connections,
                          events=journal.engine.events,inventory_transitions=journal.engine.commits)
            journal.snapshot(journal.engine,'final_state')
        atomic_json(directory/'result.json',result)
        summary={k:v for k,v in result.items() if k not in ('queries','connections','events','state',
            'initial_state','terminal_PLACE_witnesses','CAD_ambiguities','domain','first_failure','rejected_event_state')}
        atomic_json(directory/'summary.json',summary)
        journal.write('finished',status=result['evaluation_status'],classification=result.get('stop_classification'),
                      makespan_s=result.get('makespan_s'))
        print(json.dumps({k:result.get(k) for k in ('evaluation_status','stop_classification','failure_reasons',
            'error','makespan_s','computation','diagnostic_wall_time_s','cold_start_counts','budget_stops')},indent=2),flush=True)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory',type=Path,default=ROOT/'results/case2/cold_start/nominal_seed7_edge120_candidate1800')
    run(parser.parse_args().directory)
