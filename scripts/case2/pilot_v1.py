"""Prepare/run/resume Case2 Random pilot. Execution always needs explicit CLI opt-in."""
import argparse,copy,json,sys,time,traceback
from dataclasses import asdict
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src'));sys.path.insert(0,str(ROOT/'scripts/case2'))
from thesis.experiments import case2_pilot_v1 as model
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks import case2_cycle_checkpoint_v2 as store
from journal_windows_v2 import Journal,atomic_json
from compact_export_v2 import CheckpointObserver,save_compact

def read(path):return json.loads(Path(path).read_bytes())
def code_hashes():
 files=[Path(__file__),Path(model.__file__),ROOT/'src/thesis/configs/case2_pilot_v1.json',
  ROOT/'scripts/case2/journal_windows_v2.py',ROOT/'scripts/case2/compact_export_v2.py',
  ROOT/'scripts/case2/base_pose_audit_v1.py',ROOT/'scripts/case2/run_base_region_six_v1.py',
  ROOT/'src/thesis/evaluator/waypoint_motion_validator.py']
 files+=list((ROOT/'src/thesis/benchmarks').glob('case2*.py'))
 files+=list((ROOT/'src/thesis/simulation').rglob('*.py'))
 files+=list((ROOT/'src/thesis/persistence').rglob('*.py'))
 files+=list((ROOT/'src/layoutgineer').rglob('*.py'))
 for package in ('benchmarks/industrial_kitting','benchmarks/dual_robot_assembly','core','geometry','kinematics','planning','optimization/strategies','providers'):
  files+=list((ROOT/'src/thesis'/package).rglob('*.py'))
 files.append(ROOT/'src/thesis/benchmarks/industrial_kitting_pybullet.py')
 files+=list((ROOT/'scripts/case2/diagnostics').glob('*.py'))
 for directory in ('task_frames','fanuc_proxy'):files+=list((ROOT/'assets/case2'/directory).rglob('*.json'))
 from thesis.proposers.rcp_resources import selected_contract, PORTABLE, context
 portable = selected_contract() == PORTABLE
 if not portable:
  for path in (Path.home()/'Downloads/fanuc_crx_10ia_l.urdf',Path.home()/'Downloads/visual.zip'):
   if path.exists():files.append(path)
 else:
  files.append(ROOT/'src/thesis/proposers/rcp_resources.py')
 from thesis.benchmarks.case2_reachability_preflight_v1 import MODEL_PINS
 files += [ROOT/name for name in MODEL_PINS]
 result = {str(p.relative_to(ROOT)) if p.is_relative_to(ROOT) else str(p):store.file_sha(p) for p in files}
 if portable:
  result.update(context().external_hashes())
  result['resource_contract:fanuc_resources_v1']=fingerprint({'contract':PORTABLE})
 return result

def validator_contract():
 from run_base_region_six_v1 import budgets
 edge,task,total,policy=budgets()
 if (edge.max_wall_time_s,task.max_wall_time_s,total.max_wall_time_s)!=(120,600,1800):raise ValueError('pilot_validator_budget_changed')
 return {'edge':asdict(edge),'task':asdict(task),'candidate':asdict(total),'policy':policy.descriptor()}

def preflight_contract():
 from thesis.benchmarks.case2_reachability_preflight_v1 import VERSION
 return {'version':VERSION,'stage':'after geometric domain, before physical search',
  'rejection_status':'reachability_rejected','all_methods_identical':True,'replacement':False}

def prepare(root,count=10,seed=7):
 if type(count) is not int or count<1 or type(seed) is not int:raise ValueError('pilot_count_seed')
 root=Path(root).resolve()
 if root.exists():raise ValueError('pilot_fresh_root_required')
 definition=model.load_case2_domain_definition();root.mkdir(parents=True);(root/'candidates').mkdir()
 records=[]
 for index in range(count):
  candidate=model.sample(seed,index,definition);path=root/'candidates'/f'{index:04d}.json'
  atomic_json(path,candidate)
  records.append({'index':index,'path':str(path.relative_to(root)),'sha256':fingerprint(candidate),'file_sha256':store.file_sha(path)})
 config=read(ROOT/'src/thesis/configs/case2_pilot_v1.json');config.update(count=count,generation_seed=seed)
 if (config['edge_wall_s'],config['task_wall_s'],config['candidate_wall_s'],config['planning_seed'])!=(120,600,1800,7):raise ValueError('pilot_fixed_budgets_and_seed')
 manifest={'schema':'case2_random_pilot_v1','count':count,'generation_seed':seed,'planning_seed':7,
  'candidates':records,'config':config,
  'validator':validator_contract(),'reachability_preflight':preflight_contract(),'code_sha256':code_hashes(),'domain_input_sha256':dict(definition.input_sha256),
  'counting':'Every terminal proposal consumed, including out_of_domain, collision and timeout; no replacement or rejection resampling',
  'resume':'Completed proposals skipped; clean cooperative interruption with checkpoint resumes same candidate/budget; Infrastructure errors consume the proposal and reserve its full budget, stop execution; explicit resume never repeats the failed evaluation',
  'execution_opt_in_required':True,'objective':{'M0':model.M0,'A0':model.A0,'weights':[.5,.5],'clamping':False}}
 atomic_json(root/'manifest.json',manifest);(root/'manifest.sha256').write_text(store.file_sha(root/'manifest.json')+'\n',encoding='ascii')
 atomic_json(root/'results.json',{'schema':'case2_pilot_results_v1','rows':[],'sha256':fingerprint([])})
 atomic_json(root/'state.json',{'schema':'case2_pilot_state_v1','next_index':0,'consumed':0,'active':None,'finished':False})
 return manifest

def verified(root):
 root=Path(root).resolve();manifest=read(root/'manifest.json')
 if store.file_sha(root/'manifest.json')!=(root/'manifest.sha256').read_text().strip():raise ValueError('pilot_manifest_integrity')
 if manifest['code_sha256']!=code_hashes():raise ValueError('pilot_code_changed')
 if fingerprint(manifest['validator'])!=fingerprint(validator_contract()):raise ValueError('pilot_validator_changed')
 if manifest.get('reachability_preflight')!=preflight_contract():raise ValueError('pilot_preflight_changed')
 definition=model.load_case2_domain_definition()
 if manifest['domain_input_sha256']!=dict(definition.input_sha256):raise ValueError('pilot_domain_changed')
 if manifest['count']!=len(manifest['candidates']):raise ValueError('pilot_count_mismatch')
 for index,rec in enumerate(manifest['candidates']):
  c=read(root/rec['path'])
  if rec['index']!=index or store.file_sha(root/rec['path'])!=rec['file_sha256'] or fingerprint(c)!=rec['sha256'] or c!=model.sample(manifest['generation_seed'],index,definition):raise ValueError('pilot_candidate_integrity')
 return manifest

def native(candidate,checkpoint,resume,journal,stop):
 # Lazy physical imports: prepare and all sampler tests require no scene.
 from run_base_region_six_v1 import budgets
 from thesis.benchmarks.case2_evaluator import Case2Evaluator
 from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
 from base_pose_audit_v1 import check_bases,world_frames
 edge,task,total,policy=budgets();observer=CheckpointObserver(store.write)
 class Observed(GeneralCycleSession):
  def __init__(self,*a,**kw):
   super().__init__(*a,**kw);journal.ledger=self.ledger
   self.ledger.heartbeat=lambda _:journal.write('heartbeat')
  def __enter__(self):
   value=super().__enter__();self.report['pilot_scene']={'roots':check_bases(self),
    'task_frame_sha256':fingerprint(world_frames(self.scene,self.tasks))};return value
  def initial_state(self):
   state=super().initial_state();journal.last_state=copy.deepcopy(state);return state
 with patch.object(store,'write',observer),patch('thesis.benchmarks.case2_cycle_general_pybullet.GeneralCycleSession',Observed):
  result=Case2Evaluator(variant='case2_cycle_v2',planning_policy=policy,task_budget=task,candidate_budget=total,
   seed=7,checkpoint_path=checkpoint,checkpoint_format='v2',resume=resume,trajectory_reference=None,
   progress=journal.progress,stop_requested=stop).evaluate(candidate)
 return result,observer.runtime_counts

def run(root,*,resume=False,evaluate=None,stop=None):
 root=Path(root).resolve();manifest=verified(root);state=read(root/'state.json');evaluate=evaluate or native
 ledger=read(root/'results.json');records=ledger['rows']
 if ledger['sha256']!=fingerprint(records) or [r['index'] for r in records]!=list(range(len(records))):raise ValueError('pilot_results_integrity')
 if state['next_index']!=state['consumed'] or not 0<=state['consumed']<=manifest['count']:raise ValueError('pilot_state_integrity')
 if len(records) not in (state['consumed'],state['consumed']+1):raise ValueError('pilot_results_state_gap')
 if len(records)>state['consumed'] and (not state['active'] or state['active']['index']!=state['consumed']):raise ValueError('pilot_unsealed_result_state')
 for r in records:
  source=(root/r['source']).resolve()
  if not source.is_relative_to(root) or store.file_sha(source)!=r['source_sha256'] or r['candidate_sha256']!=manifest['candidates'][r['index']]['sha256']:raise ValueError('pilot_result_artifact_integrity')
 if (root/'execution_started.json').exists() and not resume:raise ValueError('pilot_resume_required')
 if not (root/'execution_started.json').exists():atomic_json(root/'execution_started.json',{'manifest_sha256':store.file_sha(root/'manifest.json'),'planning_seed':7})
 def stopped():return (root/'CANCEL').exists() or bool(stop and stop())
 def save_state():atomic_json(root/'state.json',state)
 def infrastructure(index,directory,session,journal,error,started=None):
  rec=manifest['candidates'][index]
  known=journal.ledger.report() if getattr(journal,'ledger',None) is not None else None
  accounting={'limits':manifest['validator'],'proposal_consumed':True,'reserved_candidate_wall_s':1800.,
   'observed_computation':known,'exact_consumption_known':False,'remaining_budget_reused':False}
  summary={'index':index,'candidate_sha256':rec['sha256'],'session':session,'outcome':'infrastructure_error',
   'J':None,'makespan_s':None,'paused':False,'wall_s':time.perf_counter()-started if started else None,
   'error':error,'budget_accounting':accounting}
  journal.write('infrastructure_error',index=index,candidate_sha256=rec['sha256'],error=error,budget_accounting=accounting)
  atomic_json(directory/'abandoned.json',summary)
  consume(index)
  state['halt_reason']={'outcome':'infrastructure_error','index':index,'resume_requires_explicit_invocation':True};save_state()
  print(json.dumps(summary),flush=True)
  return state
 def consume(index):
  rec=manifest['candidates'][index];directory=root/f"{index:04d}_{rec['sha256'][:12]}"
  source=directory/'abandoned.json' if (directory/'abandoned.json').exists() else sorted(directory.glob('summary_*.json'))[-1]
  summary=read(source)
  row={'index':index,'candidate_sha256':rec['sha256'],'outcome':summary['outcome'],'J':summary.get('J'),
   'makespan_s':summary.get('makespan_s'),'area':summary.get('area'),'wall_s':summary.get('wall_s'),
   'budget_accounting':summary.get('budget_accounting'),'source':str(source.relative_to(root)),'source_sha256':store.file_sha(source)}
  if index==len(records):records.append(row)
  elif index>=len(records) or records[index]!=row:raise ValueError('pilot_duplicate_or_changed_result')
  atomic_json(root/'results.json',{'schema':'case2_pilot_results_v1','rows':records,'sha256':fingerprint(records)})
  state.update(next_index=index+1,consumed=index+1,active=None,finished=index+1==manifest['count']);save_state()
 # One manager writer. A crashed process releases the OS lock. Its active
 # physical call is NEVER automatically repeated if it has no sealed result.
 guard=Journal(root/'manager') if (root/'manager').exists() else None
 if guard is None:(root/'manager').mkdir();guard=Journal(root/'manager')
 with guard._writer():
  while state['next_index']<manifest['count']:
   if stopped():return state
   index=state['next_index'];rec=manifest['candidates'][index];candidate=read(root/rec['path'])
   directory=root/f"{index:04d}_{rec['sha256'][:12]}";directory.mkdir(exist_ok=True)
   active=state['active'];session=active['session'] if active else 0
   if active:
    if (directory/'abandoned.json').exists():
     consume(index);state['halt_reason']={'outcome':'infrastructure_error','index':index};save_state();return state
    sealed=directory/f'summary_{session:03d}.json'
    if sealed.exists():
     previous=read(sealed)
     if not previous['paused']:consume(index);continue
     session+=1;resume_candidate=True
    else:
     journal=Journal(directory/f'session_{session:03d}')
     return infrastructure(index,directory,session,journal,{'type':'UnsealedProcessCrash','message':'No sealed result; no implicit physical retry'})
   else:resume_candidate=False
   session_dir=directory/f'session_{session:03d}';session_dir.mkdir(exist_ok=False)
   state['active']={'index':index,'session':session};save_state()
   state.pop('halt_reason',None)
   journal=Journal(session_dir);journal.write('candidate_start',index=index,candidate_sha256=rec['sha256'],resume=resume_candidate)
   print(json.dumps({'event':'candidate_start','index':index,'candidate_sha256':rec['sha256']}),flush=True)
   domain=model.preflight(candidate);area=model.area(candidate['layout']);cp=directory/'checkpoint_v2/manifest.json';started=time.perf_counter()
   if domain['in_domain'] is False:
    result={'candidate':candidate,'evaluation_status':'out_of_domain','simulation_complete':False,'validation_complete':True,'makespan_s':None,'domain':domain}
    runtime=dict.fromkeys(store.RUNTIME_FIELDS,0)
   elif domain['in_domain'] is not True or not domain['validation_complete']:
    raise ValueError('pilot_domain_configuration_unresolved')
   else:
    from thesis.benchmarks.case2_reachability_preflight_v1 import rejection
    preflight_report = {}
    try:
     blocked = rejection(candidate, domain, preflight_report)
    except Exception as exc:
     return infrastructure(index,directory,session,journal,{'type':type(exc).__name__,'message':str(exc),'traceback':traceback.format_exc()},started)
    if blocked is not None:
     result = blocked
     runtime = dict.fromkeys(store.RUNTIME_FIELDS, 0)
    else:
     if resume_candidate and not cp.exists():raise ValueError('pilot_resume_checkpoint_missing')
     try:
      result,runtime=evaluate(candidate,cp,resume_candidate,journal,lambda:stopped() or journal.stopped())
     except Exception as exc:
      return infrastructure(index,directory,session,journal,{'type':type(exc).__name__,'message':str(exc),'traceback':traceback.format_exc()},started)
   if domain.get('in_domain') is True:
    result.setdefault('reachability_preflight', preflight_report['reachability_preflight'])
   if result.get('error'):
    return infrastructure(index,directory,session,journal,{'type':'EvaluatorInfrastructureError','message':str(result['error'])},started)
   outcome=model.outcome(result);score=model.objective(result,area['area_m2'])
   paused=result.get('evaluation_status')=='execution_interrupted' and cp.exists()
   if paused:store.read(cp,read(cp)['payload']['identity'],candidate['schedule']['actions'])
   result.update(pilot_candidate_index=index,pilot_manifest_sha256=store.file_sha(root/'manifest.json'),
    pilot_session=session,pilot_area=area,pilot_J=score,pilot_outcome=outcome)
   save_compact(result,cp,directory/f'compact_{session:03d}.json',runtime_counts=runtime)
   witnesses=session_dir/'terminal_carried_witnesses';witnesses.mkdir()
   for i,w in enumerate(result.get('terminal_PLACE_witnesses',[])):atomic_json(witnesses/f'{i:04d}_{w["task"]}.json',w)
   summary={'index':index,'candidate_sha256':rec['sha256'],'session':session,'outcome':outcome,'J':score,
    'makespan_s':result.get('makespan_s') if score is not None else None,'area':area,'wall_s':time.perf_counter()-started,
    'computation':result.get('computation'),'failure_reasons':result.get('failure_reasons',[]),'paused':paused,
    'compact_sha256':store.file_sha(directory/f'compact_{session:03d}.json')}
   atomic_json(directory/f'summary_{session:03d}.json',summary)
   journal.last_state=result.get('state');journal.write('candidate_end',outcome=outcome,paused=paused)
   if paused:return state
   consume(index)
   print(json.dumps({'event':'candidate_end','index':index,'outcome':outcome,'wall_s':summary['wall_s'],'consumed':state['consumed']}),flush=True)
  return state

if __name__=='__main__':
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('mode',choices=('prepare','run','resume'))
 parser.add_argument('--root',type=Path,required=True);parser.add_argument('--count',type=int,default=10);parser.add_argument('--seed',type=int,default=7)
 parser.add_argument('--execute-pilot',action='store_true');args=parser.parse_args()
 if args.mode=='prepare':print(json.dumps(prepare(args.root,args.count,args.seed),indent=2))
 else:
  if not args.execute_pilot:parser.error('Explicit --execute-pilot is required; preparation never runs physical evaluations')
  print(json.dumps(run(args.root,resume=args.mode=='resume'),indent=2))
