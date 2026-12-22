"""Only archived P6 direct edge: actual Fanuc wait versus static HOME counterfactual."""
import argparse
import copy
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src'))
from thesis.benchmarks.case2_cycle_v2 import CycleBudget,CycleStop,motion_clock
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_sampled_joint_path import sample_intervals
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from check_case2_p6_after_P5 import P6Session,load as validate_parent

SOURCE=ROOT/'results/case2/cycle_v2/p6_after_P5_seed7.json'
SOURCE_SHA256='7d51d86cc0f2d66b1b54133e4f2f49fe03a7dd7ac703920674d44394ca67816b'


class DirectOnlySession(P6Session):
    def candidates(self,*args,**kwargs):raise AssertionError('IK forbidden')
    def plan(self,*args,**kwargs):raise AssertionError('Planner and fallback forbidden')
    def tool_event(self,*args,**kwargs):raise AssertionError('Tool events forbidden')


def load():
    _,_,_,profile,cad_hashes=validate_parent()
    if digest(SOURCE)!=SOURCE_SHA256:raise ValueError('P6 source report hash changed')
    source=json.loads(SOURCE.read_text())
    protected={**source['input_sha256'],**source['implementation_sha256'],str(SOURCE):SOURCE_SHA256}
    if any(digest(ROOT/k)!=v for k,v in protected.items()):raise ValueError('Protected input changed')
    edge=source['connections'][-1]
    initial=copy.deepcopy(source['state'])
    if (source['status']!='path_search_exhausted' or source['stop']!='P6:pre_place'
        or edge['from']!='retreat_pick' or edge['to']!='pre_place'
        or initial['robots']['UR5e']['joints_rad']!=edge['from_joints_rad']
        or initial['parts']['P6']['phase']!='carried' or source['inventory_transitions']):
        raise ValueError('Recorded unadvanced retreat-pick state required')
    return source,initial,edge,protected,profile,cad_hashes


def run(output):
    output=Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
        ['git','check-ignore','-q',str(output)],cwd=ROOT).returncode:raise ValueError('Fresh ignored output required')
    source,initial,edge,protected,profile,cad_hashes=load()
    a,b=edge['from_joints_rad'],edge['target_joints_rad'];n=sample_intervals(a,b,.025)
    if n!=edge['search']['evidence']['attempted_edges'][0]['interval_count']:raise ValueError('Recorded sampling differs')
    ledger=CycleBudget(MotionBudget(max_wall_time_s=20.,max_samples=n+1,max_segments=1,max_cad_verifications=32),
        CandidateBudget(max_wall_time_s=60.,max_samples=2*(n+1),max_segments=2,max_ik_trials=1,max_cad_verifications=64))
    report={'schema':'case2_P6_direct_wait_pose_counterfactual_v1','source_report':str(SOURCE),'source_sha256':SOURCE_SHA256,
        'input_sha256':protected,'implementation_sha256':{str(Path(__file__).relative_to(ROOT)):digest(__file__)},
        'scope':'Only recorded direct P6 retreat-pick to pre-place; two static Fanuc wait conditions, no IK/planner/prefix/release',
        'sampling_step_rad':.025,'interval_count':n,'from_joints_rad':a,'target_joints_rad':b,
        'seed':7,'seed_role':'Provenance only: no random search',
        'budget':{'per_case':asdict(ledger.task),'total':asdict(ledger.candidate)},'cases':[],
        'evaluator_modified':False,'schedule_modified':False,'prefix_replayed':False,'P6_completed':False,
        'release_executed':False,'inventory_updated':False,'makespan_s':None}
    started=time.perf_counter()
    for name in ('Fanuc_retreat_P5_reference','Fanuc_HOME_static_counterfactual'):
        ledger.begin(name);cost=ledger.report();local_report={'queries':[]}
        result={'case':name,'cost_before':cost,'samples':[]};report['cases'].append(result)
        try:
            with DirectOnlySession(source['candidate'],ledger,initial,local_report,cad_hashes) as backend:
                if backend.tasks['P6']!=source['P6_frames']['task']:raise ValueError('P6 frames changed')
                state=copy.deepcopy(initial)
                if name=='Fanuc_HOME_static_counterfactual':state['robots']['Fanuc']['joints_rad']=list(backend.homes['Fanuc'])
                check=copy.deepcopy(state);check['robots']['Fanuc']['joints_rad']=initial['robots']['Fanuc']['joints_rad']
                if check!=initial:raise ValueError('Counterfactual changed more than Fanuc joints')
                backend.initial=copy.deepcopy(state);backend.context=name
                result['initial_state']=copy.deepcopy(state)
                result['Fanuc_joints_rad']=state['robots']['Fanuc']['joints_rad']
                if backend.apply(copy.deepcopy(state))!=state:raise ValueError('Diagnostic restoration changed state')
                metric,clock=motion_clock(a,b,'UR5e',profile['profile']);result['motion_timing']=metric
                if name=='Fanuc_HOME_static_counterfactual':
                    parking,_=motion_clock(initial['robots']['Fanuc']['joints_rad'],backend.homes['Fanuc'],'Fanuc',profile['profile'])
                    report['proposed_parking_timing']=parking
                ledger.charge('segments');query_begin=time.perf_counter()
                print(name+' direct samples=0..'+str(n),flush=True)
                for i in range(n+1):
                    alpha=i/n;trial=copy.deepcopy(state)
                    trial['robots']['UR5e']['joints_rad']=[(1-alpha)*x+alpha*y for x,y in zip(a,b)]
                    trial['time_s']=initial['time_s']+clock(alpha)
                    ledger.charge('samples');row=backend.check(trial,'UR5e','P6','motion');ledger.guard()
                    row.update(sample_index=i,alpha=alpha);result['samples'].append(row)
                    part=row['state']['parts']['P6']
                    if not np.array_equal(np.array(row['snapshot']['TCP_world'])@np.array(part['attachment']),np.array(part['world_transform'])):
                        raise ValueError('Rigid attachment changed')
                    if row['status']!='pass':
                        result.update(status=row['status'],first_witness=copy.deepcopy(row));break
                    state=row['state']
                else:result.update(status='pass',first_witness=None)
                result.update(sample_checks=len(result['samples']),query_wall_time_s=time.perf_counter()-query_begin,
                    last_checked_state=copy.deepcopy(result['samples'][-1]['state']))
                result['CAD']=backend.resolver.stats()
        except CycleStop as exc:result.update(status=exc.status,reason=str(exc))
        result['cost_after']=ledger.report()
        result['wall_time_s']=result['cost_after']['wall_time_s']-cost['wall_time_s']
        print(name+' '+result['status']+' checks='+str(len(result['samples']))+' wall_s='+str(result['wall_time_s']),flush=True)
    ref,home=report['cases']
    recorded=edge['search']['evidence']['attempted_edges'][0]['first_failed_sample']
    witness=ref.get('first_witness')
    report['reference_witness_reproduced']=bool(witness and witness['sample_index']==recorded['sample_index']
        and witness['snapshot']['TCP_world']==recorded['TCP_world']
        and witness['snapshot']['collisions']['unexpected']==recorded['collisions']['unexpected'])
    if home['status']=='pass':
        report['schedule_proposal']={'implemented':False,
            'insert':'After P5 committed retreat, before P6 approach/grasp: explicit checked Fanuc retreat_P5 -> HOME motion',
            'waiting_UR5e':'Actual P3 retreat pose throughout parking, open/empty; P6 remains at raised source',
            'parking_collision_validation':'Not performed: only P6 direct edge authorized. Check all robot/tool/piece/self and waiting-robot samples before admitting action',
            'timing':'proposed_parking_timing is estimated joint-profile duration only; include validated direct/detour duration and any wait in future cycle results',
            'remaining_validation':'Revalidate P6 approach, grasp and retreat-pick with Fanuc HOME, then downstream edges; no prefix feasibility is inferred'}
    report['computation']=ledger.report();report['wall_time_s']=time.perf_counter()-started
    report['protected_inputs_unchanged']=all(digest(ROOT/k)==v for k,v in protected.items())
    if not report['protected_inputs_unchanged']:raise RuntimeError('Protected input changed')
    output.write_text(json.dumps(report,separators=(',',':'),allow_nan=False)+'\n')
    print(json.dumps({'cases':[(c['case'],c['status'],len(c['samples'])) for c in report['cases']],
        'reference_witness_reproduced':report['reference_witness_reproduced'],'computation':report['computation'],
        'output':str(output)},indent=2),flush=True)
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'results/case2/cycle_v2/p6_direct_Fanuc_wait_comparison_seed7.json')
    run(parser.parse_args().output)
