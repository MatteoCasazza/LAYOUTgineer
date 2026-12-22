"""One RCP normalized-gene v2 batch. No IK, paths, physical evaluator or campaign."""
import argparse,copy,difflib,importlib.metadata,json,sys,time
from pathlib import Path
from contextlib import contextmanager,ExitStack
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_campaign_ten_v1 as old
from thesis.experiments import world_campaign_groups_v2 as protocol
from journal_windows_v2 import Journal,atomic_json
api,sha,read,unseal,fp=old.api,old.sha,old.read,old.unseal,old.fp
VERSION='case2_normalized_RCP_v2_single_smoke_v1'
SOURCE=old.DEFAULT
DEFAULT=ROOT/'results/case2/wn2s1'
SEED=307

@contextmanager
def no_physics():
 import pybullet
 from thesis.kinematics import ur5e_analytic_ik
 def no(*a,**kw):raise AssertionError('This smoke forbids IK, paths and physical evaluation')
 with ExitStack() as s:
  for obj,name in [(old.physical.engine,'native'),(old.physical.engine.HandoffCase2Evaluator,'evaluate'),(ur5e_analytic_ik,'solve_tcp_ik')]+[(pybullet,n) for n in ('connect','loadURDF','calculateInverseKinematics','stepSimulation')]:s.enter_context(patch.object(obj,name,no))
  yield

def code_hashes():
 h=old.hashcode()
 for p in (Path(__file__),Path(protocol.__file__)):h[str(p.resolve())]=sha(p)
 return h

def source_pins():
 pins={}
 for name in ('manifest.json','review.json','progress.json','SDK_template.json'):
  p=SOURCE/name;pins[str(p)]=sha(p)
 for method in old.METHODS:
  for row in old.rows(SOURCE,method):
   if row['generation']!=0:raise ValueError('WC10_g0_pilot_only_required')
   p=old.directory(SOURCE,method,0,row['index'])/'summary.json';pins[str(p)]=sha(p)
 for method in ('base','rcp'):
  d=old.directory(SOURCE,method,0)
  for name in ('context.json','prompt.txt','feedback.json','schema.json','SDK_request.json','offline_HTTP_body.json','api.json','ledger.json'):
   p=d/name;pins[str(p)]=sha(p)
  for p in d.glob('attempt_*_response.json'):pins[str(p)]=sha(p)
 return pins

def blank_feedback():
 return dict(version=protocol.VERSION+':empty_own_history',best_cumulative=None,best=None,outcomes=[],observed_selectors=[],source='new method history only; no previous candidate or result imported')

def prepare(root,technical=False):
 root=Path(root).resolve();old.transport.old.legacy.common.base.check_branch()
 if root.exists() or root.is_relative_to(SOURCE.resolve()):raise ValueError('fresh_separate_root_required')
 # Hash/receipt verification only. Never resume, freeze-write or modify the old campaign.
 old.verify(SOURCE);state=old.status(SOURCE)
 if state['consumed']!=19 or state['sealed']!=19:raise ValueError('WC10_19_terminal_slots_required')
 pins=source_pins();root.mkdir(parents=True);(root/'context').mkdir();(root/'journal').mkdir()
 for name in ('scene.png','manifest.json'):(root/'context'/name).write_bytes((SOURCE/'context'/name).read_bytes())
 put=api.seal;d=old.directory(root,'rcp',0);d.mkdir(parents=True);f=blank_feedback();put(d/'feedback.json',f);schema=protocol.schema(False);put(d/'schema.json',schema)
 image=read(root/'context/manifest.json');text=protocol.prompt('rcp',image,0,f,scope='smoke');base=protocol.prompt('base',image,0,f,scope='smoke')
 if protocol.strict.strip_rcp(text)!=base:raise ValueError('Base_RCP_only_fixed_difference')
 (d/'prompt.txt').write_text(text,encoding='utf-8');(root/'context/Base_control_NOT_SENT.txt').write_text(base,encoding='utf-8')
 template=copy.deepcopy(read(SOURCE/'SDK_template.json'));template['contents'][0]['text']=text;template['config'].update(seed=SEED,maxOutputTokens=4096,responseSchema=schema);atomic_json(d/'SDK_request.json',template)
 with patch.object(old,'model',protocol):old.offline_body(d)
 body=read(d/'offline_HTTP_body.json');items=body['generationConfig']['responseSchema']['properties']['exploratory_candidates']['items']['properties']['genes']['items']
 if items.get('minimum')!=0 or items.get('maximum')!=1:raise ValueError('SDK_numeric_bounds_not_serialized')
 put(d/'context.json',dict(method='rcp',generation=0,seed=SEED,has_best=False,count=6,artifacts={n:sha(d/n) for n in ('feedback.json','schema.json','prompt.txt','SDK_request.json','offline_HTTP_body.json','serialization.json')}))
 for method in ('base','rcp'):
  original=(old.directory(SOURCE,method,0)/'prompt.txt').read_text(encoding='utf-8');new=base if method=='base' else text
  (root/'context'/f'{method}_WC10_to_v2.diff').write_text(''.join(difflib.unified_diff(original.splitlines(keepends=True),new.splitlines(keepends=True),fromfile=f'WC10_{method}_g0',tofile=f'v2_{method}_empty_history')),encoding='utf-8')
 before=read(SOURCE/'rcp/generation_000/offline_HTTP_body.json')['generationConfig']['responseSchema'];after=body['generationConfig']['responseSchema']
 (root/'context/HTTP_schema.diff').write_text(''.join(difflib.unified_diff(json.dumps(before,sort_keys=True,indent=2).splitlines(keepends=True),json.dumps(after,sort_keys=True,indent=2).splitlines(keepends=True),fromfile='WC10_HTTP_schema',tofile='v2_HTTP_schema')),encoding='utf-8')
 put(root/'source_pins.json',pins)
 m=dict(version=VERSION,protocol=protocol.VERSION,technical_fake_only=technical,method='rcp',generation=0,seed=SEED,planned=6,one_logical_batch=True,maximum_HTTP_attempts=2,retry='Only one retry on confirmed503,5s; SDK attempts1. Never400/504/uncertain send. Same frozen payload on retry.',HTTP_server_timeout_s=180,output_cap=4096,model_settings=old.SETTINGS,wall_limit_s=1800,wall_semantics='Cooperative measured invocation wall; no new work after cap. In-flight request/decode may overrun. Unknown wall halts.',maximum_decoder_calls=6,maximum_IK=0,maximum_physics=0,M=None,A=None,J=None,decoder=protocol.strict.common.decoder.VERSION,preflight='unchanged seven_pregrasp_v3',no_best=True,history_imported=False,image_sha256=sha(root/'context/scene.png'),code_sha256=code_hashes(),source_pins_sha256=sha(root/'source_pins.json'),artifacts={p.relative_to(root).as_posix():sha(p) for p in (root/'context').iterdir() if p.is_file()},initial_context_sha256=sha(d/'context.json'),SDK_version=importlib.metadata.version('google-genai'),server_schema_evidence='Installed SDK accepts and serializes minimum0/maximum1; actual Gemini HTTP acceptance pending this smoke. No offline claim that400 cannot occur.',local_parser='UNCHANGED: finite21 genes,0<=gene<1;1 remains invalid despite inclusive server maximum',readiness='After six strict-valid selectors, six ordinary decoded candidates and all original economic gates pass, plus integrity and no uncertain operations. Still no IK or physical feasibility certificate. Then prepare a new four-method campaign from zero, never import WC10 g0.')
 put(root/'manifest.json',m);Journal(root/'journal').write('preregistered',event_key='prepared',planned=6,seed=SEED);verify(root);atomic_json(root/'progress.json',status(root));return m

def verify(root):
 root=Path(root);m=unseal(root/'manifest.json')
 if m['version']!=VERSION or m['code_sha256']!=code_hashes() or m['SDK_version']!=importlib.metadata.version('google-genai'):raise ValueError('smoke_code_or_SDK_changed')
 if source_pins()!=unseal(root/'source_pins.json') or sha(root/'source_pins.json')!=m['source_pins_sha256']:raise ValueError('WC10_changed')
 for n,h in m['artifacts'].items():
  if sha(root/n)!=h:raise ValueError('frozen_artifact_changed')
 d=old.directory(root,'rcp',0);c=unseal(d/'context.json')
 if sha(d/'context.json')!=m['initial_context_sha256']:raise ValueError('context_changed')
 for n,h in c['artifacts'].items():
  if sha(d/n)!=h:raise ValueError('payload_or_prompt_changed')
 if unseal(d/'feedback.json')!=blank_feedback():raise ValueError('best_or_history_injected')
 if protocol.strict.strip_rcp((d/'prompt.txt').read_text(encoding='utf-8'))!=(root/'context/Base_control_NOT_SENT.txt').read_text(encoding='utf-8'):raise ValueError('prompt_parity')
 for p in d.glob('attempt_*_intent.json'):
  payload=p.with_name(p.name.replace('_intent.json','_payload.json'))
  if sha(payload)!=read(p)['request']['SDK_payload_sha256'] or sha(payload)!=sha(d/'SDK_request.json'):raise ValueError('attempt_payload_changed')
 if len(list(d.glob('attempt_*_intent.json')))>2:raise ValueError('HTTP_cap')
 if (d/'api.json').exists():
  a=unseal(d/'api.json')
  if a.get('response_sha256') and sha(next(d.glob('attempt_*_response.json')))!=a['response_sha256']:raise ValueError('raw_response_changed')
  if (d/'ledger.json').exists() and a.get('raw_received'):
   raw=read(next(d.glob('attempt_*_response.json')));finish=[x['finish_reason'] for x in raw['sdk_response'].get('candidates',[])];expected=protocol.ledger(raw.get('text') or json.dumps(raw.get('parsed')),None,finish)
   if unseal(d/'ledger.json')!=expected:raise ValueError('parser_raw_binding')
 for p in d.glob('slot_*/summary.json'):
  v=unseal(p)
  if v['physics_executed'] or any(v[k] is not None for k in ('M','A','J')):raise ValueError('physics_or_J_forbidden')
  for n,h in v['artifacts'].items():
   if sha(p.parent/n)!=h:raise ValueError('slot_changed')
 for log in root.rglob('progress.jsonl'):
  if log.with_name('journal_pending.json').exists():raise ValueError('journal_recovery_required')
  _,_,last=Journal._prefix(None,log.read_bytes())
  if last!=read(log.with_name('status.json'))['last_progress']:raise ValueError('journal_changed')
  for text in log.read_text().splitlines():
   e=json.loads(text)
   if e['kind']=='batch_received' and (sha(d/'api.json')!=e['API_sha256'] or sha(d/'ledger.json')!=e['ledger_sha256']):raise ValueError('batch_journal_binding')
   if e['kind']=='slot_sealed' and sha(d/f'slot_{e["index"]:03d}'/'summary.json')!=e['summary_sha256']:raise ValueError('slot_journal_binding')
   if e['kind']=='api_response_saved' and sha(log.parent/f'attempt_{e["attempt"]:03d}_response.json')!=e['response_sha256']:raise ValueError('raw_journal_binding')
   if e['kind']=='HTTP_receipt' and sha(log.parent/e['file'])!=e['sha256']:raise ValueError('HTTP_journal_binding')
 if sum(unseal(p)['decoder_calls'] for p in d.glob('slot_*/summary.json'))>6:raise ValueError('decoder_call_cap')
 if list(root.rglob('physical_started.json')):raise ValueError('physical_entry_forbidden')
 if (root/'report.json').exists() and unseal(root/'report.json')!=status(root):raise ValueError('report_changed')
 return m

def status(root):
 root=Path(root);d=old.directory(root,'rcp',0);rr=[unseal(p) for p in sorted(d.glob('slot_*/summary.json'))];apirow=unseal(d/'api.json') if (d/'api.json').exists() else None
 consumed=6 if (d/'reserved.json').exists() else 0;wall=sum(unseal(p)['wall_s'] for p in root.glob('invocations/*/finish.json'));valid=sum(r['gene_audit']['all_local_valid'] and r.get('parse_error') is None for r in rr);decoded=sum(r.get('candidate_sha256') is not None for r in rr);admitted=sum(r['admitted'] for r in rr)
 return dict(version=VERSION,planned=6,consumed=consumed,sealed=len(rr),pending=consumed-len(rr),unconsumed=6-consumed,HTTP_attempts=len(list(d.glob('attempt_*_intent.json'))),API=apirow,strict_valid_selectors=valid,decoded_candidates=decoded,admitted_gates=admitted,decode_calls=sum(r['decoder_calls'] for r in rr),wall_s=wall,halt=unseal(root/'halt.json') if (root/'halt.json').exists() else None,unknown_invocations=[str(p.parent) for p in root.glob('invocations/*/start.json') if not p.with_name('finish.json').exists()],ready_for_new_campaign=len(rr)==valid==decoded==admitted==6 and not (root/'halt.json').exists() and not any(not p.with_name('finish.json').exists() for p in root.glob('invocations/*/start.json')),physics=0,IK=0,M=None,A=None,J=None,rows=rr)

def resume(root,*,execute=False,client=None,technical=False,fault=None,sleep_fn=time.sleep):
 root=Path(root).resolve();m=unseal(root/'manifest.json')
 if m['version']!=VERSION or root.is_relative_to(SOURCE.resolve()) or not execute or technical!=m['technical_fake_only'] or technical!=(client is not None):raise ValueError('explicit_smoke_mode_required')
 with api.lock(root),no_physics(),old.physical.source.previous.prior.previous.frozen.integrity_cache():
  for p in root.rglob('journal_pending.json'):Journal(p.parent).recover()
  verify(root);d=old.directory(root,'rcp',0);journal=Journal(root/'journal');events=[json.loads(x) for x in (root/'journal/progress.jsonl').read_text().splitlines()];closed={e['index'] for e in events if e['kind']=='slot_sealed'}
  for p in sorted(d.glob('slot_*/summary.json')):
   v=unseal(p)
   if v['index'] not in closed:journal.write('slot_sealed',index=v['index'],summary_sha256=sha(p),category=v['category'],recovered=True)
  s=status(root)
  if s['sealed']==6:
   if not (root/'report.json').exists():api.seal(root/'report.json',s)
   return s
  if s['halt']:return s
  if s['unknown_invocations']:api.seal(root/'halt.json',dict(reason='unknown_invocation_no_automatic_resend'));return status(root)
  inv=root/'invocations'/str(time.time_ns());inv.mkdir(parents=True);api.seal(inv/'start.json',dict(started_unix_s=time.time()));tick=time.perf_counter()
  available=lambda:s['wall_s']+time.perf_counter()-tick<m['wall_limit_s']
  try:
   if not available():return status(root)
   with patch.object(old,'model',protocol):a,ledger=old.receive(root,'rcp',0,client,sleep_fn)
   d=old.directory(root,'rcp',0);Journal(root/'journal').write('batch_received',API_sha256=sha(d/'api.json'),ledger_sha256=sha(d/'ledger.json'))
   if not a.get('raw_received') and not isinstance((a.get('error') or {}).get('status_code'),int):api.seal(root/'halt.json',dict(reason='uncertain_API_no_resend'))
   if fault:fault('after_response',-1)
   for i in range(6):
    if not available():return status(root)
    out=d/f'slot_{i:03d}';out.mkdir(exist_ok=True)
    if (out/'summary.json').exists():continue
    entry=ledger['slots'][i]
    if not (out/'raw.json').exists():api.seal(out/'raw.json',entry)
    if not (out/'encoding.json').exists():
     if (out/'encoding_started.json').exists():api.seal(root/'halt.json',dict(reason='uncertain_encoding_no_redecode',index=i));return status(root)
     if ledger['processable']:
      api.seal(out/'encoding_started.json',dict(raw_sha256=sha(out/'raw.json')))
      if fault:fault('during_encoding',i)
      e=protocol.strict.process(entry['raw'],i,'rcp',None)
     else:e=dict(category='infrastructure_error' if a['outcome']=='infrastructure_error' else 'input_invalid' if entry.get('error') else 'not_processed_batch_rejected',admitted=False,reason=entry.get('error') or ledger['error'],decoder_calls=0,candidate=None,candidate_sha256=None)
     api.seal(out/'encoding.json',e)
     if fault:fault('after_encoding',i)
    e=unseal(out/'encoding.json');v=dict(index=i,raw_request=entry['raw'],parse_error=entry.get('error'),gene_audit=protocol.gene_audit(entry['raw']),category=e['category'],reason=e.get('reason'),admitted=bool(e['admitted']),genotype=e.get('genotype'),genotype_sha256=e.get('genotype_sha256'),candidate=e.get('candidate'),candidate_sha256=e.get('candidate_sha256'),domain=(e.get('decoded') or {}).get('domain'),preflight=(e.get('decoded') or {}).get('preflight'),decoder_calls=e.get('decoder_calls',0),duplicate_of=next((x['index'] for x in status(root)['rows'] if e.get('candidate_sha256') and x.get('candidate_sha256')==e['candidate_sha256']),None),physics_executed=False,M=None,A=None,J=None,artifacts={p.name:sha(p) for p in out.glob('*.json') if p.name!='summary.json'})
    api.seal(out/'summary.json',v)
    if fault:fault('after_seal',i)
    Journal(root/'journal').write('slot_sealed',index=i,summary_sha256=sha(out/'summary.json'),category=v['category']);atomic_json(root/'progress.json',status(root));print(json.dumps(dict(slot=i,category=v['category'],valid_genes=v['gene_audit']['all_local_valid'],decoded=v['candidate_sha256'] is not None,gate_admitted=v['admitted'],physics=0)),flush=True)
  finally:api.seal(inv/'finish.json',dict(wall_s=time.perf_counter()-tick));atomic_json(root/'progress.json',status(root))
  result=status(root)
  if result['sealed']==6 and not (root/'report.json').exists():api.seal(root/'report.json',result)
  verify(root);return result

if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','resume'));p.add_argument('--root',type=Path,default=DEFAULT);p.add_argument('--execute',action='store_true');a=p.parse_args()
 with no_physics(),old.physical.source.previous.prior.previous.frozen.integrity_cache():
  if a.mode=='prepare':prepare(a.root);v=status(a.root)
  elif a.mode in ('verify','status'):verify(a.root);v=status(a.root)
  else:v=resume(a.root,execute=a.execute)
 print(json.dumps({k:v for k,v in v.items() if k!='rows'},indent=2))
