"""Six graduated preregistered base XY/yaw probes with independent root readbacks."""
import argparse
import copy
from dataclasses import asdict,replace
from datetime import datetime,timezone
import gc
import hashlib
import json
from pathlib import Path
import signal
import subprocess
import sys
import time
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src'))
sys.path.insert(0,str(ROOT/'scripts/case2/diagnostics'))
from run_case2_nominal_cold_start import Journal,atomic_json,NOMINAL
from thesis.benchmarks.case2_cycle_candidate import fingerprint,validate
from thesis.benchmarks.case2_cycle_policy import TaskFrontierPolicy
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks import case2_cycle_checkpoint_v2 as store

OUTPUT=ROOT/'results/case2/probes/base_region_six_seed7_compact_v2_20261019'
RULES=(('A',(('UR5e_base','x',.01),('UR5e_base','y',.01),('UR5e_base','yaw',.025))),
       ('B',(('UR5e_base','x',-.02),('UR5e_base','y',.01),('UR5e_base','yaw',-.05))),
       ('C',(('UR5e_base','y',-.03),('UR5e_base','yaw',.075))),
       ('D',(('Fanuc_base','x',-.01),('Fanuc_base','y',.01),('Fanuc_base','yaw',-.025))),
       ('E',(('Fanuc_base','x',.02),('Fanuc_base','y',-.01),('Fanuc_base','yaw',.05))),
       ('F',(('Fanuc_base','x',-.03),('Fanuc_base','yaw',-.075))))
from base_pose_audit_v1 import nominal_world_frames,record_entry,record_sample
from compact_export_v2 import CheckpointObserver,export_result
from thesis.benchmarks.case2_domain import load_case2_domain_definition,_world_corners
from thesis.benchmarks.case2_candidate import PlanarPose
import math

def area(layout,definition):
    points=[p for name,boxes in definition.footprints for box in boxes
            for p in _world_corners(PlanarPose(**layout[name]),box)]
    bounds={axis:(min(p[i] for p in points),max(p[i] for p in points)) for i,axis in enumerate(('x','y'))}
    return {'bounds':bounds,'area_m2':(bounds['x'][1]-bounds['x'][0])*(bounds['y'][1]-bounds['y'][0])}

def budgets():
    edge=MotionBudget(max_wall_time_s=120.,max_samples=6000,max_segments=512,max_ik_trials=2000,max_trials_per_endpoint=26,max_cad_verifications=128)
    task=MotionBudget(max_wall_time_s=600.,max_samples=40000,max_segments=4096,max_ik_trials=4000,max_trials_per_endpoint=26,max_cad_verifications=512)
    total=CandidateBudget(max_wall_time_s=1800.,max_samples=120000,max_segments=12288,max_ik_trials=12000,max_cad_verifications=1536)
    policy=TaskFrontierPolicy(edge=edge,refine_place_contact=True)
    policy=replace(policy,portfolio=replace(policy.portfolio,direct_checks=256))
    return edge,task,total,policy

def prepare(folder,report_mode='extended'):
    folder=Path(folder).resolve()
    if folder.exists():raise ValueError('Fresh preregistration directory required')
    nominal=json.loads(NOMINAL.read_bytes())
    assert fingerprint(nominal)=='5740d39ed59814c6f584ed72b28d3ee27e1688635ace2fe5537ebff9d7d8a19b'
    phase1=ROOT/'results/case2/offline/deferred_export_comparison_v1/verification_and_timings.json'
    assert json.loads(phase1.read_bytes())['status']=='pass','Phase 1 must pass before preregistration'
    definition=load_case2_domain_definition();records=[]
    nominal_area=area(nominal['layout'],definition)
    fixed_frames=nominal_world_frames(nominal)
    for label,changes in RULES:
        value=copy.deepcopy(nominal)
        for resource,axis,delta in changes:value['layout'][resource][axis]+=delta
        canonical,_,domain=validate(value)
        assert domain['in_domain'] is True and domain['validation_complete']
        assert canonical['allocation']==nominal['allocation'] and canonical['schedule']==nominal['schedule']
        touched={(r,a) for r,a,d in changes}
        for name,pose in nominal['layout'].items():
            for axis,v in pose.items():
                if (name,axis) not in touched:assert canonical['layout'][name][axis]==v
        records.append({'id':label,'changes':[{'resource':r,'axis':a,'delta':d,'units':'rad' if a=='yaw' else 'm','nominal_pose':nominal['layout'][r],'pose':canonical['layout'][r]} for r,a,d in changes],
            'candidate':canonical,'candidate_sha256':fingerprint(canonical),'domain':domain,'in_domain':True,
            'area':area(canonical['layout'],definition)})
    assert len({r['candidate_sha256'] for r in records})==6
    assert all(r['area']['area_m2']!=nominal_area['area_m2'] for r in records)
    folder.mkdir(parents=True);(folder/'candidates').mkdir()
    for record in records:
        file=folder/'candidates'/(record['id']+'.json');atomic_json(file,record.pop('candidate'))
        record.update(path=str(file.relative_to(folder)),file_sha256=store.file_sha(file))
    atomic_json(folder/'nominal_world_frames.json',fixed_frames)
    edge,task,total,policy=budgets()
    frozen=[Path(__file__),Path(__file__).with_name('compact_export_v2.py'),Path(__file__).with_name('base_pose_audit_v1.py')]
    frozen+=list((ROOT/'src/thesis/benchmarks').glob('case2*.py'))
    frozen+=[ROOT/'src/thesis/evaluator/waypoint_motion_validator.py',ROOT/'scripts/case2/diagnostics/run_case2_nominal_cold_start.py']
    registry={'schema':'case2_base_region_six_preregistration_v1','registered_utc':datetime.now(timezone.utc).isoformat(),
        'generation_rule':'Fixed graduated base deltas: UR5e A(+10,+10mm,+.025rad), B(-20,+10mm,-.050rad), C(0,-30mm,+.075rad); Fanuc D(-10,+10mm,-.025rad), E(+20,-10mm,+.050rad), F(-30,0mm,-.075rad). No RNG, outcome-based selection or replacement.',
        'generation_seed':7,'RNG_used':False,'planning_seed':7,'nominal_sha256':fingerprint(nominal),
        'nominal_file_sha256':store.file_sha(NOMINAL),'candidate_order':['A','B','C','D','E','F'],'candidates':records,
        'edge_budget':asdict(edge),'task_budget':asdict(task),'candidate_budget':asdict(total),'policy':policy.descriptor(),
        'release_policy':'deterministic_exact_goal_pose','Fanuc_targets':'case2_fanuc_equivalent_targets_v1',
        'refinement_failure_handling':'branch-local contact_geometry_mismatch/ik_not_found rejection; physical gates unchanged; global stops preserved',
        'checkpoint_format':'v2','report_mode':report_mode,'automatic_retries':0,'resume':False,'trajectory_reference':None,
        'evaluation_limit':6,'selection_after_results':False,'cheap_checks':'All: domain before execution, both HOME + fresh IK/limits/FK at grasp and place for all seven tasks on initial snapshot before frontier; endpoint audit is reachability only, not transported collision certification. Same candidate ledger; no target or trajectory reuse. Native task endpoint collision gates remain mandatory.',
        'base_domain':'Existing exact mounting-footprint table containment and non-overlap; yaw [-pi,pi); no extra margins',
        'nominal_area':nominal_area,'fixed_world_frame_sha256':fingerprint(fixed_frames),'fixed_world_frame_file_sha256':store.file_sha(folder/'nominal_world_frames.json'),
        'implementation_sha256':store.file_sha(__file__),'frozen_code_sha256':{str(p.relative_to(ROOT)):store.file_sha(p) for p in frozen},
        'phase1_verification_sha256':store.file_sha(phase1),
        'implementation_commit':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()}
    atomic_json(folder/'registration.json',registry)
    (folder/'registration.sha256').write_text(store.file_sha(folder/'registration.json')+'\n',encoding='ascii')
    print(json.dumps({'registered':6,'registry_sha256':store.file_sha(folder/'registration.json'),'report_mode':report_mode,
        'candidates':[{k:r[k] for k in ('id','changes','candidate_sha256','file_sha256','in_domain','area')} for r in records]},indent=2),flush=True)
    return registry

def registered(folder):
    folder=Path(folder).resolve()
    assert store.file_sha(folder/'registration.json')==(folder/'registration.sha256').read_text().strip()
    registry=json.loads((folder/'registration.json').read_bytes())
    assert registry['implementation_sha256']==store.file_sha(__file__)
    assert registry['nominal_file_sha256']==store.file_sha(NOMINAL)
    assert store.file_sha(folder/'nominal_world_frames.json')==registry['fixed_world_frame_file_sha256']
    for name,digest in registry['frozen_code_sha256'].items():assert store.file_sha(ROOT/name)==digest
    assert store.file_sha(ROOT/'results/case2/offline/deferred_export_comparison_v1/verification_and_timings.json')==registry['phase1_verification_sha256']
    for record in registry['candidates']:
        file=folder/record['path'];assert store.file_sha(file)==record['file_sha256']
        assert fingerprint(json.loads(file.read_bytes()))==record['candidate_sha256']
    return registry

def classification(result):
    status=result.get('evaluation_status');reasons=result.get('failure_reasons',[])
    if status=='contact_geometry_mismatch':return 'contatto non qualificato'
    if status=='domain_invalid':return 'dominio invalido'
    if result.get('error') or status=='configuration_error':return 'altra causa'
    if status=='pass' and result.get('simulation_complete') and result.get('validation_complete'):
        return 'feasible'
    if status in ('timeout','path_search_exhausted','execution_interrupted') or result.get('CAD_timeouts') or result.get('completion')=='incomplete':
        return 'ricerca inconclusiva'
    if status=='collision' and not result.get('error'):return 'collisione'
    return 'altra causa'

def run_one(folder,label):
    folder=Path(folder).resolve();registry=registered(folder)
    record=next(r for r in registry['candidates'] if r['id']==label)
    candidate=json.loads((folder/record['path']).read_bytes())
    directory=folder/('probe_'+label)
    if directory.exists():raise ValueError('One evaluation per candidate; no overwrite/relaunch')
    directory.mkdir();journal=Journal(directory)
    edge,task,total,policy=budgets()
    observer=CheckpointObserver(store.write)
    assert fingerprint(policy.descriptor())==fingerprint(registry['policy'])
    atomic_json(directory/'started.json',{'utc':datetime.now(timezone.utc).isoformat(),
        'registry_sha256':store.file_sha(folder/'registration.json'),'candidate_sha256':record['candidate_sha256'],
        'candidate_id':label,'one_cold_start_only':True})
    counts={'scenes':0,'initial_state_calls':0,'path_search_calls':0,'endpoint_calls':0,'archive_read_attempts':0,'reference_calls':0}
    active={'id':'scene_setup','phase':'load'};timing={'search_s':0.,'scene_creation_s':0.}
    def progress(message):
        if message.startswith('ACTION ') and ' START ' in message:
            active['id']=message.split()[1];active['phase']='start'
        journal.progress(message)
    class Observed(GeneralCycleSession):
        def __init__(self,*a,**kw):
            super().__init__(*a,**kw);journal.ledger=self.ledger
            self.ledger.heartbeat=lambda _:journal.write('heartbeat',candidate_id=label,active_action=active['id'],active_phase=active['phase'])
        def __enter__(self):
            counts['scenes']+=1;assert counts['scenes']==1
            t=time.perf_counter()
            try:
                value=super().__enter__()
                try:self.report['base_audit']=record_entry(self,registry['fixed_world_frame_sha256'])
                except BaseException:
                    self.__exit__(*sys.exc_info());raise
                return value
            finally:timing['scene_creation_s']+=time.perf_counter()-t
        def check(self,state,robot,pid,phase,contact=False):
            if phase in ('initial_HOME','resume_boundary'):
                active['id']=phase;active['phase']=robot
            row=super().check(state,robot,pid,phase,contact)
            record_sample(self)
            return row
        def initial_state(self):
            counts['initial_state_calls']+=1;assert counts['initial_state_calls']==1
            state=super().initial_state();journal.last_state=copy.deepcopy(state)
            from thesis.benchmarks.case2_cycle_v2 import CycleStop
            audit={'domain':record['domain'],'HOME':[],'endpoints':[],
                   'semantics':'Fresh nominal grasp/place endpoint IK/limits/FK only; collision and carried-part validity require native frontier/replay. No preflight joints reused.'}
            self.report['cheap_checks']=audit;t=time.perf_counter()
            for robot in ('UR5e','Fanuc'):
                self.ledger.charge('samples')
                row=self.check(copy.deepcopy(state),robot,None,'initial_HOME')
                audit['HOME'].append({'robot':robot,'status':row['status'],'snapshot':row.get('snapshot')})
                if row['status']!='pass':raise CycleStop('cheap_HOME_rejected:'+robot,row['status'])
            for pid in ('P1','P2','P3','P4','P5','P6','P7'):
                robot=candidate['allocation'][pid]['robot']
                for stage in ('grasp','place'):
                    active.update(id='cheap_'+pid,phase=stage)
                    t0=time.perf_counter()
                    try:
                        options=super().candidates(copy.deepcopy(state),robot,pid,stage,self.ledger)
                        audit['endpoints'].append({'task':pid,'robot':robot,'stage':stage,'count':len(options),
                            'status':'pass' if options else 'bounded_IK_inconclusive','wall_s':time.perf_counter()-t0,
                            'joints_reused':False})
                    except CycleStop as exc:
                        audit['endpoints'].append({'task':pid,'robot':robot,'stage':stage,'status':exc.status,'reason':str(exc)})
                        raise
                    finally:self.apply(copy.deepcopy(state))
            audit['wall_s']=time.perf_counter()-t
            active.update(id='initial_HOME',phase='complete')
            return state
        def candidates(self,state,robot,pid,stage,ledger):
            active['phase']=stage;counts['endpoint_calls']+=1
            journal.write('fresh_IK_start',task=pid,stage=stage)
            rows=super().candidates(state,robot,pid,stage,ledger)
            journal.write('fresh_IK_done',task=pid,stage=stage,count=len(rows))
            return rows
        def plan(self,state,robot,pid,stage,*a,**kw):
            active['phase']=stage;counts['path_search_calls']+=1;t=time.perf_counter()
            try:return super().plan(state,robot,pid,stage,*a,**kw)
            finally:timing['search_s']+=time.perf_counter()-t
    def read_guard(original):
        def read(path,*a,**kw):
            actual=path.resolve()
            if actual.is_relative_to(ROOT/'results') and not actual.is_relative_to(directory):
                counts['archive_read_attempts']+=1
                raise AssertionError('No prior results, cross-hash trajectories or checkpoints may be read')
            return original(path,*a,**kw)
        return read
    def no_reference(*a,**kw):
        counts['reference_calls']+=1;raise AssertionError('No trajectory proposals imported')
    oldsignal=signal.getsignal(signal.SIGINT);signal.signal(signal.SIGINT,lambda *_:setattr(journal,'interrupted',True))
    started=time.perf_counter()
    try:
        with patch.object(store,'write',observer),patch('thesis.benchmarks.case2_cycle_general_pybullet.GeneralCycleSession',Observed),\
             patch('thesis.benchmarks.case2_cycle_actions.ReferenceProposals',no_reference),\
             patch.object(Path,'read_text',read_guard(Path.read_text)),patch.object(Path,'read_bytes',read_guard(Path.read_bytes)):
            result=Case2Evaluator(variant='case2_cycle_v2',planning_policy=policy,task_budget=task,candidate_budget=total,
                seed=7,progress=progress,checkpoint_path=directory/'checkpoint_v2/manifest.json',checkpoint_format='v2',
                resume=False,trajectory_reference=None,stop_requested=journal.stopped).evaluate(candidate)
    finally:signal.signal(signal.SIGINT,oldsignal)
    evaluator_wall=time.perf_counter()-started
    assert fingerprint(candidate)==record['candidate_sha256'] and counts['archive_read_attempts']==counts['reference_calls']==0
    assert counts['scenes']<=1 and counts['initial_state_calls']<=1
    status=classification(result)
    if status=='feasible':
        assert len(result['inventory_transitions'])==7
        assert result['checkpoint']['next_action_index']==10
    else:result['makespan_s']=None;result['cycle_time_s']=None
    result.update(preregistration_sha256=store.file_sha(folder/'registration.json'),candidate_id=label,
        probe_counts=counts,evaluator_wall_s=evaluator_wall,probe_timing=timing,
        no_cross_candidate_trajectory_reuse=True,automatic_retries=0)
    if result.get('first_failure'):atomic_json(directory/'stop_witness.json',result['first_failure'])
    export_start=time.perf_counter()
    export_info=export_result(result,directory/'checkpoint_v2/manifest.json',directory,mode=registry['report_mode'],runtime_counts=observer.runtime_counts)
    witness_dir=directory/'terminal_carried_witnesses';witness_dir.mkdir()
    for index,witness in enumerate(result.get('terminal_PLACE_witnesses',[])):
        atomic_json(witness_dir/f'{index:04d}_{witness["task"]}.json',witness)
    summary={'id':label,'candidate_sha256':record['candidate_sha256'],'perturbation':record['changes'],'area':record['area'],'report_mode':registry['report_mode'],'export_info':export_info,'checkpoint_write_wall_s':observer.wall_s,'base_audit':result.get('base_audit'),'cheap_checks':result.get('cheap_checks'),
        'first_stop':None if status=='feasible' else {'action':active['id'],'phase':active['phase'],'reasons':result.get('failure_reasons',[]),'witness':'stop_witness.json' if result.get('first_failure') else None},
        'reached_action':active['id'],'reached_phase':active['phase'],'outcome':status,'raw_status':result['evaluation_status'],
        'failure_reasons':result.get('failure_reasons'),'error':result.get('error'),'evaluator_wall_s':evaluator_wall,
        'export_wall_s':time.perf_counter()-export_start,'runner_wall_s':time.perf_counter()-started,
        'checks':result['computation']['samples'],'computation':result['computation'],
        'makespan_s':result.get('makespan_s') if status=='feasible' else None,
        'completed_actions':[a['id'] for a in result.get('actions',[]) if a['status']=='pass'],
        'completed_tasks':[c['task'] for c in result.get('inventory_transitions',[])],
        'checkpoint':result.get('checkpoint'),'budget_stops':result.get('budget_stops',[]),
        'terminal_witness_count':len(result.get('terminal_PLACE_witnesses',[])),
        'probe_counts':counts,'search_wall_s':timing['search_s'],'CAD_timeouts':result.get('CAD_timeouts',[])}
    atomic_json(directory/'summary.json',summary)
    journal.last_state=result.get('state');journal.write('finished',candidate_id=label,outcome=status)
    registered(folder)
    print('PROBE RESULT '+json.dumps(summary,separators=(',',':')),flush=True)
    return summary

def run_all(folder):
    folder=Path(folder).resolve();registry=registered(folder)
    with (folder/'execution_started.json').open('x',encoding='utf-8') as stream:
        json.dump({'utc':datetime.now(timezone.utc).isoformat(),'order':registry['candidate_order'],'limit':6},stream)
    summaries=[]
    for record in registry['candidates']:
        label=record['id'];t=time.perf_counter()
        print('START FIXED PROBE '+label+' '+record['candidate_sha256'],flush=True)
        code=subprocess.run([sys.executable,'-u',str(Path(__file__).resolve()),'one','--root',str(folder),'--id',label],cwd=ROOT).returncode
        target=folder/('probe_'+label)/'summary.json'
        if code==0 and target.exists():summary=json.loads(target.read_bytes())
        else:
            summary={'id':label,'candidate_sha256':record['candidate_sha256'],'outcome':'altra causa',
                'raw_status':'runner_process_error','returncode':code,'runner_wall_s':time.perf_counter()-t,
                'makespan_s':None,'checks':None,'reached_action':None}
            atomic_json(folder/('probe_'+label)/'runner_failure.json',summary)
        summaries.append(summary)
        atomic_json(folder/'probe_summaries.json',summaries)
    assert len(summaries)==6
    registered(folder)
    print('SIX FIXED PROBES FINISHED',flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('mode',choices=('prepare','one','all'));parser.add_argument('--root',type=Path,default=OUTPUT);parser.add_argument('--id',choices=('A','B','C','D','E','F'))
    parser.add_argument('--report-mode',choices=('extended','compact'),default='extended')
    args=parser.parse_args()
    if args.mode=='prepare':prepare(args.root,args.report_mode)
    elif args.mode=='one':
        if not args.id:parser.error('--id required for one')
        run_one(args.root,args.id)
    else:run_all(args.root)
