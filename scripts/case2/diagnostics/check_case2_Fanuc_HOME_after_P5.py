"""Explicit checked empty Fanuc parking after P5; no P6 or evaluator changes."""
import argparse
import copy
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src'))
from thesis.benchmarks.case2_cycle_v2 import CycleBudget,CycleEngine,CycleStop,VARIANT
from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from check_case2_p6_after_P5 import load as load_post_P5,SOURCE,SOURCE_SHA256,DIAGNOSTIC
from check_case2_cycle_v2_p2_suffix import state_hash


class ParkingSession(PyBulletCycleSession):
    def __init__(self,candidate,ledger,initial,report):
        super().__init__(candidate,ledger)
        self.initial,self.report=copy.deepcopy(initial),report
        self.mode='executed'

    def guard_state(self,state):
        if state['robots']['UR5e']!=self.initial['robots']['UR5e']:raise CycleStop('waiting_UR5e_changed','incomplete')
        if state['parts']!=self.initial['parts']:raise CycleStop('parking_changed_piece_state','incomplete')
        if state['inventory']!=self.initial['inventory']:raise CycleStop('parking_changed_inventory','incomplete')
        if state['robots']['Fanuc']['holding'] is not None or state['robots']['Fanuc']['tool_closed']:
            raise CycleStop('parking_Fanuc_not_empty_vacuum_off','incomplete')

    def candidates(self,*args,**kwargs):raise AssertionError('No IK during parking')
    def tool_event(self,*args,**kwargs):raise AssertionError('No tool event during parking')

    def plan(self,*args,**kwargs):
        self.mode='search_probe'
        try:return super().plan(*args,**kwargs)
        finally:self.mode='executed'

    def check(self,state,robot,task,phase,contact=False):
        if robot!='Fanuc' or task is not None or contact:raise ValueError('Only empty Fanuc parking allowed')
        self.guard_state(state);begin=time.perf_counter()
        row=super().check(state,robot,task,phase,contact)
        self.guard_state(row['state'])
        self.report['queries'].append({'index':len(self.report['queries']),'mode':self.mode,
            'phase':phase,**copy.deepcopy(row),'wall_time_s':time.perf_counter()-begin})
        return row


def run(output,checkpoint):
    for path in (output,checkpoint):
        path=Path(path).resolve()
        if path.exists() or not path.is_relative_to(ROOT/'results') or subprocess.run(
            ['git','check-ignore','-q',str(path)],cwd=ROOT).returncode:raise ValueError('Fresh ignored outputs required')
    output,checkpoint=Path(output).resolve(),Path(checkpoint).resolve()
    if output==checkpoint:raise ValueError('Distinct report and checkpoint required')
    source,initial,protected,profile,_=load_post_P5()
    ledger=CycleBudget(MotionBudget(max_wall_time_s=30.,max_samples=2048,max_segments=128,max_cad_verifications=1),
        CandidateBudget(max_wall_time_s=60.,max_samples=2048,max_segments=128,max_ik_trials=1,max_cad_verifications=1))
    report={'schema':'case2_Fanuc_HOME_after_P5_diagnostic_v1','variant':VARIANT,'diagnostic_variant':DIAGNOSTIC,
        'seed':7,'candidate':source['candidate'],'scope':'Only explicit Fanuc retreat P5 -> HOME; no P6 motion or prefix replay',
        'source_checkpoint':{'path':str(SOURCE),'sha256':SOURCE_SHA256,'state_sha256':state_hash(initial)},
        'input_sha256':protected,'implementation_sha256':{str(Path(__file__).relative_to(ROOT)):digest(__file__)},
        'timing_profile':profile,'budget':{'motion':asdict(ledger.task),'total':asdict(ledger.candidate),
            'planner':{'seed':7,'max_nodes':64,'max_proposals':256,'sampling_step_rad':.025}},
        'initial_state':initial,'queries':[],'P6_started':False,'prefix_replayed':False,'release_executed':False,
        'inventory_updated':False,'evaluator_modified':False,'cycle_complete':False,'makespan_s':None,
        'checkpoint_written':False}
    engine=backend=None
    print('Fanuc retreat_P5 -> HOME seed=7 budget='+str(report['budget']),flush=True)
    try:
        with ParkingSession(source['candidate'],ledger,initial,report) as backend:
            restored=backend.apply(copy.deepcopy(initial))
            if restored!=initial:raise ValueError('Post-P5 restoration changed state')
            engine=CycleEngine(backend,restored,ledger,profile['profile'],7,lambda m:print(m,flush=True))
            ledger.begin('Fanuc_HOME_after_P5')
            engine.state=engine.sample(engine.state,'Fanuc',None,'motion')['state']
            report['target_HOME_joints_rad']=list(backend.homes['Fanuc'])
            engine.connect('Fanuc',None,'HOME_after_P5',backend.homes['Fanuc'])
            if engine.state['robots']['Fanuc']['joints_rad']!=backend.homes['Fanuc']:raise CycleStop('HOME_not_reached','incomplete')
            backend.guard_state(engine.state);ledger.guard()
            report.update(status='pass_parking_diagnostic',stop='Fanuc_HOME_after_P5_before_P6',
                motion_duration_s=engine.state['time_s']-initial['time_s'])
    except CycleStop as exc:
        report.update(status=exc.status,reason=str(exc),stop='Fanuc_HOME_after_P5')
        if engine is not None and hasattr(engine,'failure'):report['first_failure']=engine.failure
    except Exception as exc:report.update(status='incomplete',reason=type(exc).__name__+': '+str(exc))
    finally:
        report.update(computation=ledger.report(),state=copy.deepcopy(engine.state if engine else initial))
        if engine is not None:report.update(connections=engine.connections,events=engine.events,inventory_transitions=engine.commits)
    if report.get('status')=='pass_parking_diagnostic' and report['computation']['wall_time_s']>=ledger.candidate.max_wall_time_s:
        report.update(status='path_search_exhausted',reason='candidate_wall_budget_including_cleanup')
    report['first_rejected_query']=next((q for q in report['queries'] if q['status']!='pass'),None)
    report['protected_inputs_unchanged']=all(digest(ROOT/k)==v for k,v in protected.items())
    if not report['protected_inputs_unchanged']:raise RuntimeError('Protected input changed')
    if report.get('status')=='pass_parking_diagnostic':
        report.update(checkpoint_written=True,checkpoint_path=str(checkpoint),checkpoint_state_sha256=state_hash(report['state']))
    output.write_text(json.dumps(report,separators=(',',':'),allow_nan=False)+'\n')
    if report['checkpoint_written']:
        saved={'schema':'case2_cycle_v2_Fanuc_parked_after_P5_checkpoint_v1','variant':VARIANT,
            'diagnostic_variant':DIAGNOSTIC,'status':'verified_parking_suffix_only','candidate':source['candidate'],
            'state':report['state'],'state_sha256':state_hash(report['state']),
            'report':{'path':str(output),'sha256':digest(output)},'source_checkpoint':report['source_checkpoint'],
            'timing_profile':profile,'P6_started':False,'prefix_replayed':False,'makespan_s':None,
            'scope':'Post-P5 checkpoint plus explicit validated Fanuc parking; prefix chain checked by hashes, not replayed'}
        checkpoint.write_text(json.dumps(saved,separators=(',',':'),allow_nan=False)+'\n')
    print(json.dumps({'status':report['status'],'reason':report.get('reason'),'motion_duration_s':report.get('motion_duration_s'),
        'cost':report['computation'],'checkpoint_written':report['checkpoint_written'],'output':str(output)},indent=2),flush=True)
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'results/case2/cycle_v2/Fanuc_HOME_after_P5_seed7.json')
    parser.add_argument('--checkpoint',type=Path,default=ROOT/'results/case2/cycle_v2/Fanuc_HOME_after_P5_checkpoint_seed7.json')
    args=parser.parse_args();run(args.output,args.checkpoint)
