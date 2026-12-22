"""Prepare/resume ONLY an 18-slot world-target/GA6 smoke; no physical evaluator."""
from thesis.proposers.rcp_resources import source_reference_hash
import sys,json,copy,time,argparse,csv
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_ga_smoke_v1 as prior
import wg1_base_retry_v1 as retry
from thesis.experiments import world_target_refinement_v1 as model
from thesis.experiments import world_target_inverse_v1 as inverse
from thesis.experiments import ga_case1_population6_v1 as ga
old=prior.old;read=prior.read;sha=prior.sha;unseal=prior.unseal;put=prior.put
VERSION='case2_world_target_GA6_smoke_v1';METHODS=('base','rcp','ga');SEED=211
PROTECTED=('s5','s5c1','sv2','wg1','wg1b1');BASE_PATHS=tuple(prior.hashes())
DEFAULT=ROOT/'results/case2/wt1'


def hashes():
 paths=list(BASE_PATHS)+[Path(__file__).relative_to(ROOT).as_posix()]+[Path(m.__file__).relative_to(ROOT).as_posix() for m in (model,inverse,ga)]+['scripts/case2/offline_world_inverse_v1.py']
 return {p:source_reference_hash(p,ROOT,sha) for p in paths}


def snapshot():return {n:prior.previous.frozen.inventory(ROOT/'results/case2'/n) for n in PROTECTED}


def verify_sources():
 prior.previous.verify(ROOT/'results/case2/sv2');old.verify(ROOT/'results/case2/s5')
 prior.verify(ROOT/'results/case2/wg1');retry.verify(ROOT/'results/case2/wg1b1')
 certificate=ROOT/'results/case2/offline/world_inverse_local_v1_20261028/final_integrity.json';c=read(certificate)
 if c['integrity']!='PASS' or c['decoder_calls_cohort']!=970:raise ValueError('inverse_offline_qualification')
 for p,h in c['code_sha256'].items():
  if sha(ROOT/p)!=h:raise ValueError('inverse_study_code_changed')


def origin():
 value=dict(VLM={},GA=dict(population=6,initial_population=None,seed=7,parents_imported=False))
 for method in ('base','rcp'):
  history=old.legacy.rows(ROOT/'results/case2/sv2',method);previous=[r for r in history if r['generation']==4]
  protocol=model.Protocol(method,history=history,proof=lambda row,m=method:prior.previous.saved_proof(ROOT/'results/case2/sv2',m,row))
  f=protocol.feedback(previous,2)
  value['VLM'][method]=dict(source_boundary=5,history=history,feedback=f,incumbent=f['best_cumulative'])
 return value


@contextmanager
def bound(root,method):
 root=Path(root)
 class Frozen(model.Protocol):
  def __init__(self):super().__init__(method);self.VERSION=VERSION+'_'+method
  def prompt(self,image_manifest,count,generation,prior=None):
   if count!=6 or generation!=0:raise ValueError('one_smoke_batch_only')
   return (root/'context'/(method+'_prompt.txt')).read_text(encoding='utf-8')
 with old.scoped(),patch.object(old.engine,'model',Frozen()),patch.object(old.engine,'code_hashes',hashes),patch.object(old.engine.v2,'RecordingClient',old.legacy.common.CapturedClient):yield


def prepare(root,*,technical=False):
 root=Path(root).resolve();old.legacy.common.base.check_branch()
 if root.exists():raise ValueError('fresh_world_target_smoke_root_required')
 verify_sources();protected=snapshot();context=origin();root.mkdir(parents=True);(root/'context').mkdir();(root/'journal').mkdir()
 put(root/'source_inventory.json',protected);put(root/'origin.json',context)
 image=ROOT/'results/case2/sv2/base/context/scene.png';im=ROOT/'results/case2/sv2/base/context/manifest.json'
 context_pins={};arms={}
 for method in ('base','rcp'):
  f=context['VLM'][method]['feedback'];protocol=model.Protocol(method)
  text=protocol.prompt(read(im),6,5,f)
  (root/'context'/f'{method}_prompt.txt').write_bytes(text.encode());put(root/'context'/f'{method}_feedback.json',f)
  context_pins[f'{method}_prompt.txt']=sha(root/'context'/f'{method}_prompt.txt');context_pins[f'{method}_feedback.json']=sha(root/'context'/f'{method}_feedback.json')
  with bound(root,method):child=old.engine.prepare(root/method,image,im,batch_size=6,generations=1,seed=SEED)
  d=root/method/'generation_000';d.mkdir()
  (d/'prompt.txt').write_bytes(text.encode());old.legacy.save(d/'feedback.json',f)
  ctx=dict(schema=VERSION+':generation',generation=0,source_history_boundary=5,seed=SEED,count=6,parent_manifest_sha256=sha(root/method/'manifest.json'),prompt_sha256=sha(d/'prompt.txt'),feedback_sha256=sha(d/'feedback.json'),image_sha256=child['image_sha256'])
  old.legacy.save(d/'manifest.json',ctx);arms[method]=dict(manifest_sha256=sha(root/method/'manifest.json'),context_sha256=sha(d/'manifest.json'))
 m=dict(schema=VERSION,technical_fake_only=technical,planned_slots=18,methods={m:6 for m in METHODS},source_inventory_sha256=sha(root/'source_inventory.json'),origin_sha256=sha(root/'origin.json'),context_pins=context_pins,arms=arms,code_sha256=hashes(),generation_seed=SEED,GA_seed=7,planning_seed=7,physical_budget_reference_s=[120,600,1800],model_settings=child['model_settings'],image_sha256=child['image_sha256'],schema_sha256=child['response_schema_sha256'],catalog_sha256=child['catalog_sha256'],GA=dict(label=ga.LABEL,population=6,generation=0,selection='Case1 complete-J only, uniform fallback; selection tested offline, initial six independently drawn here',other_operators='unchanged Case2: two parent draws, crossover also without J; per-source mutation .3 fraction .1, order mutation .2, no elitism'),maximum_logical_API_requests=2,maximum_transport_attempts=2*child['model_settings']['api_max_attempts'],maximum_decoder_calls=24,maximum_physical_evaluations=0,wall_limit_s=3600,wall_policy='Cooperative across all methods/resumes: no new batch/slot after elapsed limit; current request or bounded decode may finish. Not a hard deadline.',scope='Technical smoke only. Own historical sv2 verified complete incumbent is frozen context, never a new proposal or score. No GA parents, historical trajectories or checkpoints imported. Not the proposed N10 campaign.',local_target_rule='Strict world_delta format; literal finite deltas, no hard locality radius gate. Domain/preflight unchanged. Roundtrip discrepancy is explicit encoding_unresolved, actual genes/layout retained; no repair, replacement or physical infeasibility claim.',uncertain_operations='No automatic resend/redecode after unclosed invocation; preserve state for explicit recovery.')
 put(root/'manifest.json',m);(root/'manifest.sha256').write_text(sha(root/'manifest.json')+'\n');verify(root);return publish(root)


def verify(root):
 root=Path(root);m=unseal(root/'manifest.json')
 if m['schema']!=VERSION or sha(root/'manifest.json')!=(root/'manifest.sha256').read_text().strip() or m['code_sha256']!=hashes():raise ValueError('smoke_manifest_code_integrity')
 for name,key in (('source_inventory.json','source_inventory_sha256'),('origin.json','origin_sha256')):
  if sha(root/name)!=m[key]:raise ValueError('smoke_provenance_changed')
 if snapshot()!=unseal(root/'source_inventory.json'):raise ValueError('historical_results_changed')
 for name,h in m['context_pins'].items():
  if sha(root/'context'/name)!=h:raise ValueError('context_prompt_feedback_changed')
 for method,arm in m['arms'].items():
  child=root/method;d=child/'generation_000'
  if sha(child/'manifest.json')!=arm['manifest_sha256'] or sha(d/'manifest.json')!=arm['context_sha256']:raise ValueError('child_manifest_integrity')
  with bound(root,method):old.engine.verified(child)
  ctx=read(d/'manifest.json')
  if sha(d/'prompt.txt')!=ctx['prompt_sha256'] or sha(d/'feedback.json')!=ctx['feedback_sha256']:raise ValueError('generation_context_changed')
  for p in d.glob('attempt_*_intent.json'):
   req=read(p)['request'];payload=p.with_name(p.name.replace('_intent.json','_payload.json'));h=req.get('SDK_payload_sha256')
   if h and sha(payload)!=h:raise ValueError('SDK_payload_changed')
  if (d/'api.json').exists():
   api=read(d/'api.json')
   if api.get('response') and sha(d/api['response'])!=api['response_sha256']:raise ValueError('raw_API_response_changed')
   if (d/'batch_ledger.json').exists() and unseal(d/'batch_ledger.json')['API_receipt_sha256']!=sha(d/'api.json'):raise ValueError('batch_ledger_changed')
 for p in root.glob('*/slots/*/summary.json'):
  row=unseal(p)
  if row['physics_executed'] or any(row[k] is not None for k in ('M','A','J')):raise ValueError('smoke_physics_or_score_forbidden')
  for name,h in row['artifacts'].items():
   if sha(p.parent/name)!=h:raise ValueError('slot_artifact_changed')
 for p in root.rglob('progress.jsonl'):
  if p.with_name('journal_pending.json').exists():raise ValueError('explicit_journal_recovery_required')
  _,_,last=old.engine.Journal._prefix(None,p.read_bytes())
  if last!=read(p.with_name('status.json'))['last_progress']:raise ValueError('journal_integrity')
 log=root/'journal/progress.jsonl'
 if log.exists():
  for line in log.read_bytes().splitlines():
   e=json.loads(line)
   if e['kind']=='slot_sealed':
    method,index=e['slot'].split('/');p=root/method/'slots'/('s'+index[1:].zfill(2))/'summary.json'
    if sha(p)!=e['summary_sha256']:raise ValueError('slot_journal_binding')
   elif e['kind']=='batch_received':
    d=root/e['method']/'generation_000'
    if sha(d/'api.json')!=e['receipt_sha256'] or sha(d/'batch_ledger.json')!=e['ledger_sha256']:raise ValueError('batch_journal_binding')
 if sum(unseal(p)['decoder_call_budget'] for p in root.glob('*/slots/*/encoding_start.json'))>m['maximum_decoder_calls']:raise ValueError('allocated_decoder_budget_exceeded')
 return m


def publish(root):
 root=Path(root);methods={};api_wall=decode_wall=0.;allrows=[]
 for method in METHODS:
  rows=[unseal(p) for p in sorted((root/method/'slots').glob('*/summary.json'))];d=root/method/'generation_000'
  consumed=len(list((root/method/'slots').glob('*/raw.json'))) if method=='ga' else 6 if (d/'api.json').exists() or list(d.glob('attempt_*_intent.json')) else 0
  api=old.engine.api_accounting(root/method) if method!='ga' else None
  if api:api_wall+=api['generation_wall_s']
  ledger=unseal(d/'batch_ledger.json') if (d/'batch_ledger.json').exists() else None
  methods[method]=dict(planned=6,consumed=consumed,sealed=len(rows),pending=consumed-len(rows),unconsumed=6-consumed,admitted=sum(x['admitted'] for x in rows),categories={k:sum(x['category']==k for x in rows) for k in {x['category'] for x in rows}},API=api,model_entries_received=ledger['ledger']['received'] if ledger else None,extra_outputs=len(ledger['ledger']['extra_entries']) if ledger else 0,complete=0,best_J=None,rows=rows)
  allrows+=rows
  decode_wall+=sum(unseal(p)['wall_s'] for p in (root/method/'slots').glob('*/encoding.json'))
 starts=list((root/'invocations').glob('*/start.json'));unknown=[str(p.parent) for p in starts if not p.with_name('finish.json').exists()];wall=sum(unseal(p.with_name('finish.json'))['wall_s'] for p in starts if p.with_name('finish.json').exists())
 state=dict(allocated_decoder_calls=sum(unseal(p)['decoder_call_budget'] for p in root.glob('*/slots/*/encoding_start.json')),schema=VERSION,planned=18,consumed=sum(v['consumed'] for v in methods.values()),sealed=sum(v['sealed'] for v in methods.values()),methods=methods,wall_s=wall,API_wall_s=api_wall,decoder_gate_wall_s=decode_wall,overhead_wall_s=max(0.,wall-api_wall-decode_wall),physical_wall_s=0,complete=0,best_J=None,unclosed_invocations=unknown,halt=unseal(root/'halt.json') if (root/'halt.json').exists() else None,physical_evaluations=0,decoder_calls=sum(r['decoder_calls'] for r in allrows))
 old.legacy.atomic_json(root/'progress.json',dict(payload=state,sha256=old.legacy.fingerprint(state)))
 if allrows:
  keys=['slot_id','method','category','admitted','genotype_sha256','candidate_sha256','duplicate_of','source_context_duplicate_of','desired_pose','actual_pose','target_match','target_errors','genotype','M','A','J']
  with (root/'results.csv').open('w',newline='',encoding='utf-8-sig') as f:
   w=csv.DictWriter(f,keys);w.writeheader();w.writerows({k:json.dumps(r.get(k)) if isinstance(r.get(k),(dict,list)) else r.get(k) for k in keys} for r in allrows)
 return state


def seal(root,method,i,output,record):
 if (output/'summary.json').exists():return unseal(output/'summary.json')
 existing=[unseal(p) for p in (root/method/'slots').glob('*/summary.json')];origin_data=unseal(root/'origin.json')
 history=origin_data['VLM'][method]['history'] if method!='ga' else []
 h=record.get('candidate_sha256');duplicate=next((r['slot_id'] for r in existing if h and r['candidate_sha256']==h),None);historical=next((r['slot_id'] for r in history if h and r['candidate_sha256']==h),None)
 request=record.get('raw_request') or {};source=request.get('source');actual=(record.get('candidate') or {}).get('layout',{});desired=record.get('desired_layout') or {}
 row=dict(slot_id=method+'/s'+str(i),method=method,generation=5 if method!='ga' else 0,transport_generation=0,index=i,complete=False,continuous_replay_PASS=False,selector=dict(layout=actual,order_id=record['genotype']['order_id']) if record.get('candidate') else None,locality=record.get('locality_from_best'),world_target_observation=dict(request=record.get('raw_request'),desired_pose=desired.get(source),actual_pose=actual.get(source),target_match=record.get('target_match'),target_errors=record.get('target_errors'),encoding_category=record['category'],reason=record.get('reason')),category=record['category'],admitted=record['admitted'],raw_request=record.get('raw_request'),genotype=record.get('genotype'),genotype_sha256=record.get('genotype_sha256'),candidate_sha256=h,duplicate_of=duplicate,source_context_duplicate_of=historical,desired_pose=desired.get(source),actual_pose=actual.get(source),target_match=record.get('target_match'),target_errors=record.get('target_errors'),decoder_calls=record.get('decoder_calls',0),M=None,A=None,J=None,physics_executed=False,artifacts={p.name:sha(p) for p in output.glob('*.json') if p.name!='summary.json'})
 put(output/'summary.json',row);return row


def resume(root,*,method,execute=False,clients=None,sleep_fn=time.sleep,fault=None,clock=time.perf_counter):
 root=Path(root);began=clock();m=unseal(root/'manifest.json')
 if method not in METHODS or not execute or m['technical_fake_only']!=(clients is not None):raise ValueError('explicit_method_execute_client_mode_required')
 manager=root/'manager';manager.mkdir(exist_ok=True)
 with old.engine.Journal(manager)._writer(),prior.previous.frozen.integrity_cache():
  for p in root.rglob('journal_pending.json'):old.engine.Journal(p.parent).recover()
  verify(root);state=publish(root)
  if state['halt'] or state['methods'][method]['sealed']==6:return state
  if state['unclosed_invocations']:put(root/'halt.json',dict(reason='uncertain_operation_no_automatic_resend_or_redecode'));return publish(root)
  inv=root/'invocations'/str(time.time_ns());inv.mkdir(parents=True);put(inv/'start.json',dict(method=method,started_unix_s=time.time()))
  def available():return state['wall_s']+clock()-began<m['wall_limit_s']
  try:
   if not available():return None
   if method!='ga':
    d=root/method/'generation_000'
    with bound(root,method):api=old.legacy.common._original_generate(root/method,d,read(d/'manifest.json'),read(root/method/'manifest.json'),(clients or {}).get(method),sleep_fn)
    path=d/'batch_ledger.json'
    if not path.exists():
     if api['outcome']=='infrastructure_error':ledger=dict(reserved_slots=6,received=0,count_match=False,slots=[dict(index=i,raw=None,error='infrastructure_error') for i in range(6)],extra_entries=[],error=api.get('error'))
     else:
      raw=read(d/api['response']);text=raw.get('text') or json.dumps(raw.get('parsed'));ledger=model.ledger(text)
     put(path,dict(API_receipt_sha256=sha(d/'api.json'),ledger=ledger))
    ledger=unseal(path)['ledger'];old.legacy.emit(root,'batch:'+method,'batch_received',method=method,receipt_sha256=sha(d/'api.json'),ledger_sha256=sha(path))
    if fault:fault('after_response',method)
   for i in range(6):
    if not available():return None
    output=root/method/'slots'/f's{i:02d}';output.mkdir(parents=True,exist_ok=True)
    if not (output/'summary.json').exists():
     if not (output/'raw.json').exists():
      raw=ga.propose('ga',7,0,i,i,[]) if method=='ga' else ledger['slots'][i]
      put(output/'raw.json',raw)
     raw=unseal(output/'raw.json')
     if not (output/'encoding.json').exists():
      if (output/'encoding_start.json').exists():
       put(root/'halt.json',dict(reason='uncertain_encoding_no_automatic_redecode',slot=method+'/s'+str(i)));return None
      budget=2 if method!='ga' and i<3 else 1
      put(output/'encoding_start.json',dict(slot=method+'/s'+str(i),decoder_call_budget=budget,raw_sha256=sha(output/'raw.json')))
      if fault:fault('during_encoding',method+'/'+str(i))
      if method=='ga':
       tick=clock();g=raw['genotype'];decoded=model.common.decoder.decode(g,'ga','smoke_ga_'+str(i));record=dict(raw_request=g,genotype=g,genotype_sha256=model.fingerprint(g),decoded=decoded,candidate=decoded.get('candidate'),candidate_sha256=decoded.get('candidate_sha256'),category=model.decoded_category(decoded),admitted=bool(decoded.get('admitted')),decoder_calls=1,wall_s=clock()-tick)
      elif raw['error']:record=dict(raw_request=raw['raw'],category='infrastructure_error' if raw['error']=='infrastructure_error' else 'input_invalid',reason=raw['error'],admitted=False,decoder_calls=0,wall_s=0.)
      else:record=model.process(raw['raw'],i,method,unseal(root/'origin.json')['VLM'][method]['incumbent'])
      put(output/'encoding.json',record)
     record=unseal(output/'encoding.json')
     if fault:fault('after_decode',method+'/'+str(i))
     row=seal(root,method,i,output,record)
     if fault:fault('after_summary',method+'/'+str(i))
    row=unseal(output/'summary.json');old.legacy.emit(root,'sealed:'+method+str(i),'slot_sealed',slot=row['slot_id'],summary_sha256=sha(output/'summary.json'))
    print(json.dumps(dict(method=method,slot=i,category=row['category'],target_match=row['target_match'],physics=False,J=None)),flush=True)
  finally:put(inv/'finish.json',dict(method=method,wall_s=clock()-began));publish(root)
 return publish(root)


def review(root):
 verify(root);s=publish(root);fail=[]
 if s['sealed']!=18:fail.append('pending_slots')
 if s['unclosed_invocations'] or s['halt']:fail.append('uncertain_operation')
 if s['decoder_calls']>24:fail.append('decoder_budget')
 for method in ('base','rcp'):
  p=Path(root)/method/'generation_000/batch_ledger.json'
  if not p.exists() or not unseal(p)['ledger']['count_match']:fail.append(method+':HTTP_JSON_six_slots')
 value=dict(status='PASS' if not fail else 'FAIL',failures=fail,criteria='Integrity, accounting, six-slot/raw evidence, explicit target errors, no physical calls. No domain/feasibility acceptance threshold.',progress_sha256=sha(Path(root)/'progress.json'))
 put(Path(root)/'review.json',value);return value


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','resume','review'));p.add_argument('--root',type=Path,default=DEFAULT);p.add_argument('--method',choices=METHODS);p.add_argument('--execute',action='store_true');a=p.parse_args()
 with prior.previous.frozen.integrity_cache():
  if a.mode=='prepare':v=prepare(a.root)
  elif a.mode=='verify':verify(a.root);v=dict(integrity='PASS')
  elif a.mode=='status':verify(a.root);v=publish(a.root)
  elif a.mode=='review':v=review(a.root)
  else:v=resume(a.root,method=a.method,execute=a.execute) or unseal(a.root/'progress.json')
 if 'methods' in v:v={k:value for k,value in v.items() if k!='methods'}
 print(json.dumps(v,indent=2))
if __name__=='__main__':main()
