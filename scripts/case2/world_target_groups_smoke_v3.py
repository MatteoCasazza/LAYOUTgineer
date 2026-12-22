"""WT3: one grouped Base request, stop before decoder on incomplete response."""
from thesis.proposers.rcp_resources import source_reference_hash
import sys,json,copy,time,argparse,base64,hashlib,importlib.metadata,difflib
from pathlib import Path
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_target_base_cap_v2 as transport
from thesis.experiments import world_target_groups_v3 as grouped
old=transport.old;previous=transport.previous;read=transport.read;sha=transport.sha;put=transport.put;unseal=transport.unseal
VERSION='case2_WT3_grouped_Base_smoke_v3';SOURCE=ROOT/'results/case2/wt2';DEFAULT=ROOT/'results/case2/wt3';CAP=4096
BASE_PATHS=tuple(transport.hashes())


def hashes():return {p:source_reference_hash(p,ROOT,sha) for p in list(BASE_PATHS)+[Path(__file__).relative_to(ROOT).as_posix(),Path(grouped.__file__).relative_to(ROOT).as_posix()]}
def snapshot():return {n:previous.prior.previous.frozen.inventory(ROOT/'results/case2'/n) for n in ('wt1','wt2')}
def settings():return dict(unseal(SOURCE/'manifest.json')['model_settings'],api_max_attempts=1)


def source_audit():
 transport.verify(SOURCE)
 d=SOURCE/'base/generation_000';api=read(d/'api.json');response=read(d/api['response']);http=unseal(d/'http_000_000.json')
 if api['returned_count']!=6 or response['sdk_response']['candidates'][0]['finish_reason']!='STOP' or http['status_code']!=200:raise ValueError('WT2_audit_state_changed')
 errors=[]
 for i in range(6):
  p=SOURCE/'base/slots'/f's{i:02d}';r=unseal(p/'summary.json');e=unseal(p/'encoding.json')
  if r['category']!='input_invalid' or r['decoder_calls']!=0:raise ValueError('WT2_slot_state_changed')
  errors.append(dict(slot=i,reason=e['reason'],raw=e['raw_request'],summary_sha256=sha(p/'summary.json')))
 return dict(status='PASS',source_manifest_sha256=sha(SOURCE/'manifest.json'),response_sha256=sha(d/api['response']),HTTP_receipt_sha256=sha(d/'http_000_000.json'),HTTP=200,finish_reason='STOP',output_tokens=response['sdk_response']['usage_metadata']['candidates_token_count'],returned_count=6,decoder_calls=0,slot_errors=errors,WT1_WT2_reopened=0)


def offline_HTTP_body(root):
 import httpx
 from google.genai import types
 captured=[];version=grouped.strict.common.decoder.VERSION;order=read(SOURCE/'base/schedule_catalog.json')['records'][0]['order_id']
 fixture=dict(local_candidates=[dict(kind='world_delta',source='source_P'+str(i+1),dx_m=0.,dy_m=0.,dyaw_rad=0.) for i in range(3)],exploratory_candidates=[dict(kind='exploratory_genes',version=version,genes=[.5]*21,order_id=order) for i in range(3)])
 def reply(request):
  captured.append(bytes(request.content));return httpx.Response(200,json={'candidates':[{'content':{'parts':[{'text':json.dumps(fixture)}],'role':'model'},'finishReason':'STOP'}],'modelVersion':'offline-mock'})
 client=transport._SDK_CLIENT(api_key='offline-placeholder-not-a-credential',http_options=types.HttpOptions(retry_options=types.HttpRetryOptions(attempts=1),client_args={'transport':httpx.MockTransport(reply)}))
 try:client.models.generate_content(**transport.frozen_kwargs(root))
 finally:client.close()
 if len(captured)!=1 or b'offline-placeholder-not-a-credential' in captured[0]:raise ValueError('offline_serializer_scope')
 body=json.loads(captured[0]);cfg=body['generationConfig'];schema=cfg['responseSchema']
 if cfg['maxOutputTokens']!=CAP or cfg['temperature']!=.8 or cfg['seed']!=211:raise ValueError('serialized_config_changed')
 if set(schema['required'])!=set(grouped.GROUPS):raise ValueError('serialized_top_contract')
 for group in grouped.GROUPS:
  a=schema['properties'][group];item=a['items']
  if grouped.SDK_array_bound(a,'minItems')!=3 or grouped.SDK_array_bound(a,'maxItems')!=3 or set(item['required'])!=set(item['properties']):raise ValueError('serialized_required_or_cardinality')
 path=Path(root)/'offline_HTTP_body.json';path.write_bytes(captured[0])
 return dict(scope='Real SDK serializer with httpx MockTransport and dummy credential; fixture is not model output and consumes no slot',mock_HTTP_calls=1,real_API_calls=0,body_sha256=sha(path),body_bytes=len(captured[0]),actual_schema_complexity=grouped.complexity(schema))


@contextmanager
def bound(root):
 from google import genai
 from google.genai import types
 root=Path(root);observer=transport.HTTPObserver(root);factory=genai.Client
 class Frozen(grouped.strict.Protocol):
  def __init__(self):
   super().__init__('base');self.VERSION=VERSION+'_base'
   selector=SimpleNamespace(**{k:v for k,v in vars(self.selector).items() if not k.startswith('__')});selector.__file__=self.selector.__file__;selector.settings=settings;self.selector=selector
  def schema(self,count):
   if count!=6:raise ValueError('six_slots')
   return grouped.schema()
  def prompt(self,image_manifest,count,generation,prior=None):
   if count!=6 or generation!=0:raise ValueError('one_grouped_Base_batch_only')
   return (root/'context/prompt.txt').read_text(encoding='utf-8')
 class Captured(old.legacy.common.CapturedClient):
  def generate_content(self,**kwargs):
   fixed=transport.frozen_kwargs(root)
   if old.legacy.common.sdk_payload(fixed)!=read(root/'SDK_request.json'):raise ValueError('SDK_payload_mismatch_no_send')
   observer.attempt=len(list(self.directory.glob('attempt_*_intent.json')));observer.began=time.perf_counter();return super().generate_content(**fixed)
 def configured(**kwargs):
  kwargs.setdefault('http_options',types.HttpOptions(timeout=180000,headers={'X-Server-Timeout':'180'},retry_options=types.HttpRetryOptions(attempts=1),client_args={'event_hooks':{'response':[observer]}}));return factory(**kwargs)
 with old.scoped(),patch.object(old.engine,'model',Frozen()),patch.object(old.engine,'code_hashes',hashes),patch.object(old.engine.v2,'RecordingClient',Captured),patch.object(genai,'Client',configured),patch.object(transport.adapter,'TRANSIENT_STATUS_CODES',set()):yield observer


def prepare(root,*,technical=False):
 root=Path(root).resolve();old.legacy.common.base.check_branch()
 if root.exists():raise ValueError('fresh_WT3_root_required')
 audit=source_audit();protected=snapshot();origin=unseal(SOURCE/'origin.json')
 inc=origin['VLM']['base']['incumbent']
 if inc is None:raise ValueError('verified_incumbent_required_no_fallback_layout')
 grouped.strict.validate_incumbent(inc,'base')
 root.mkdir(parents=True);(root/'context').mkdir();(root/'journal').mkdir()
 put(root/'source_audit.json',audit);put(root/'source_inventory.json',protected);put(root/'origin.json',origin)
 before=(SOURCE/'context/prompt.txt').read_text(encoding='utf-8');prompt=grouped.prompt_from(before)
 (root/'context/prompt.txt').write_bytes(prompt.encode());(root/'context/feedback.json').write_bytes((SOURCE/'context/feedback.json').read_bytes())
 diff=''.join(difflib.unified_diff(before.splitlines(keepends=True),prompt.splitlines(keepends=True),fromfile='WT2_prompt',tofile='WT3_grouped_prompt'))
 (root/'context/prompt.diff').write_text(diff,encoding='utf-8')
 planned=copy.deepcopy(read(SOURCE/'SDK_request.json'));planned['contents'][0]['text']=prompt;planned['config']['responseSchema']=grouped.schema();planned['config']['maxOutputTokens']=CAP
 old.legacy.save(root/'SDK_request.json',planned)
 if old.legacy.common.sdk_payload(transport.frozen_kwargs(root))!=planned:raise ValueError('SDK_roundtrip_failed')
 put(root/'offline_serialization.json',offline_HTTP_body(root))
 with bound(root):child=old.engine.prepare(root/'base',SOURCE/'base/context/scene.png',SOURCE/'base/context/manifest.json',batch_size=6,generations=1,seed=211)
 d=root/'base/generation_000';d.mkdir();(d/'prompt.txt').write_bytes(prompt.encode());(d/'feedback.json').write_bytes((root/'context/feedback.json').read_bytes())
 ctx=read(SOURCE/'base/generation_000/manifest.json');ctx.update(parent_manifest_sha256=sha(root/'base/manifest.json'),prompt_sha256=sha(d/'prompt.txt'));old.legacy.save(d/'manifest.json',ctx)
 contract=dict(version=VERSION,response_contract=grouped.VERSION,technical_fake_only=technical,source_root=str(SOURCE),source_manifest_sha256=audit['source_manifest_sha256'],code_sha256=hashes(),artifact_sha256={name:sha(root/name) for name in ['source_audit.json','source_inventory.json','origin.json','SDK_request.json','offline_serialization.json','offline_HTTP_body.json','context/prompt.txt','context/feedback.json','context/prompt.diff','base/manifest.json','base/generation_000/manifest.json']},SDK_version=importlib.metadata.version('google-genai'),httpx_version=importlib.metadata.version('httpx'),model_settings=child['model_settings'],generation_seed=211,planning_seed=7,cap_output_tokens=CAP,maximum_logical_batches=1,maximum_HTTP_attempts=1,automatic_retries=0,retry_policy='Stop on first400,503 or any other service/transport error; no resend of uncertain sends or invalid/incomplete outputs',HTTP_timeout_s=180,server_timeout_s=180,planned_slots=6,slot_mapping=[dict(slot=i,group=grouped.GROUPS[i//3],index=i%3) for i in range(6)],schema_complexity=grouped.complexity(grouped.schema()),maximum_decoder_calls=9,maximum_physical_evaluations=0,physical_budget_reference_s=[120,600,1800],wall_limit_s=900,wall_policy='Cooperative, cumulative across resumes: no new work after limit; in-flight bounded request/decode may complete. Not a hard deadline.',stop_policy='HTTP/service error, non-STOP, invalid JSON/envelope/cardinality or ANY strict slot parse failure: conserve raw and seal six reservations, zero decoder. No partial prefix processing or replacement. Complete valid batch: process six ordinary decoder/gates only, then stop.',old_WT1_WT2_reopened=0,accounting='One provider response consumes six reservations; missing/invalid and duplicates counted, extras archived separately. API success is separate from schema success, encoding and gate. M/A/J remain null.',no_physics=True)
 put(root/'manifest.json',contract);(root/'manifest.sha256').write_text(sha(root/'manifest.json')+'\n');verify(root);return publish(root)


def verify(root):
 root=Path(root);m=unseal(root/'manifest.json')
 if sha(root/'manifest.json')!=(root/'manifest.sha256').read_text().strip() or m['version']!=VERSION or m['code_sha256']!=hashes():raise ValueError('WT3_manifest_code_changed')
 if m['SDK_version']!=importlib.metadata.version('google-genai') or m['httpx_version']!=importlib.metadata.version('httpx'):raise ValueError('SDK_HTTP_version_changed_before_send')
 for name,h in m['artifact_sha256'].items():
  if sha(root/name)!=h:raise ValueError('WT3_frozen_artifact_changed:'+name)
 if snapshot()!=unseal(root/'source_inventory.json'):raise ValueError('WT1_WT2_changed')
 if (root/'rcp').exists() or (root/'ga').exists():raise ValueError('Base_only')
 with bound(root):old.engine.verified(root/'base')
 d=root/'base/generation_000';ctx=read(d/'manifest.json');planned=read(root/'SDK_request.json')
 if sha(d/'prompt.txt')!=ctx['prompt_sha256'] or sha(d/'feedback.json')!=ctx['feedback_sha256']:raise ValueError('generation_context_changed')
 if old.legacy.common.sdk_payload(transport.frozen_kwargs(root))!=planned:raise ValueError('frozen_SDK_changed')
 if planned['contents'][0]['text']!=(root/'context/prompt.txt').read_text(encoding='utf-8') or planned['config']['responseSchema']!=grouped.schema() or planned['config']['maxOutputTokens']!=4096:raise ValueError('SDK_prompt_schema_cap_changed')
 if hashlib.sha256(base64.b64decode(planned['contents'][1]['inline_data']['data_base64'])).hexdigest()!=sha(root/'base/context/scene.png'):raise ValueError('SDK_image_changed')
 for p in d.glob('attempt_*_intent.json'):
  payload=p.with_name(p.name.replace('_intent.json','_payload.json'));h=read(p)['request']['SDK_payload_sha256']
  if sha(payload)!=h or h!=sha(root/'SDK_request.json'):raise ValueError('attempt_SDK_changed')
 if len(list(d.glob('attempt_*_intent.json')))>1:raise ValueError('single_attempt_exceeded')
 if (d/'api.json').exists():
  api=read(d/'api.json')
  if api.get('response') and sha(d/api['response'])!=api['response_sha256']:raise ValueError('response_changed')
  if (d/'batch_ledger.json').exists() and unseal(d/'batch_ledger.json')['API_receipt_sha256']!=sha(d/'api.json'):raise ValueError('batch_API_binding')
 for p in root.glob('base/slots/*/summary.json'):
  r=unseal(p)
  if r['physics_executed'] or any(r[k] is not None for k in ('M','A','J')):raise ValueError('physics_or_score_forbidden')
  for name,h in r['artifacts'].items():
   if sha(p.parent/name)!=h:raise ValueError('slot_changed')
 for p in root.rglob('progress.jsonl'):
  if p.with_name('journal_pending.json').exists():raise ValueError('journal_recovery_required')
  _,_,last=old.engine.Journal._prefix(None,p.read_bytes())
  if last!=read(p.with_name('status.json'))['last_progress']:raise ValueError('journal_changed')
  for line in p.read_bytes().splitlines():
   e=json.loads(line)
   if e['kind']=='slot_sealed' and sha(root/'base/slots'/f's{e["index"]:02d}'/'summary.json')!=e['summary_sha256']:raise ValueError('slot_event_binding')
   if e['kind']=='batch_received' and (sha(d/'api.json')!=e['API_receipt_sha256'] or sha(d/'batch_ledger.json')!=e['ledger_sha256']):raise ValueError('batch_event_binding')
   if e['kind']=='http_headers_saved' and sha(p.parent/e['http_receipt'])!=e['http_receipt_sha256']:raise ValueError('HTTP_event_binding')
   if e['kind']=='api_attempt_intent' and read(p.parent/f'attempt_{e["attempt"]:03d}_intent.json')['request']!=e['request']:raise ValueError('API_intent_event_binding')
   if e['kind']=='api_response_saved' and sha(p.parent/f'attempt_{e["attempt"]:03d}_response.json')!=e['response_sha256']:raise ValueError('API_raw_event_binding')
   if e['kind']=='api_attempt_error' and read(p.parent/f'attempt_{e["attempt"]:03d}_error.json')['error']!=e['error']:raise ValueError('API_error_event_binding')
 if sum(unseal(p)['decoder_call_budget'] for p in root.glob('base/slots/*/encoding_start.json'))>9:raise ValueError('decoder_budget')
 return m


def response_ledger(root,raw,error):
 if raw is None:
  return dict(version=grouped.VERSION,processable=False,error=error or 'response_absent',received=None,reserved_slots=6,finish_reasons=[],raw_envelope=None,adapter_output=None,extra_entries=[],slots=[dict(index=i,group=grouped.GROUPS[i//3],group_index=i%3,source_present=False,raw=None,error='infrastructure_error') for i in range(6)])
 text=raw.get('text') if raw.get('text') is not None else json.dumps(raw.get('parsed'))
 finish=[x.get('finish_reason') for x in (raw.get('sdk_response') or {}).get('candidates') or []]
 return grouped.ledger(text,unseal(Path(root)/'origin.json')['VLM']['base']['incumbent'],finish_reasons=finish)


def receive(root,client=None,*,fault=None):
 root=Path(root);d=root/'base/generation_000';receipt=d/'api.json';ledgerpath=d/'batch_ledger.json'
 if receipt.exists():
  api=read(receipt)
  if api.get('response') and sha(d/api['response'])!=api['response_sha256']:raise ValueError('raw_receipt_changed')
  if not ledgerpath.exists():
   raw=read(d/api['response']) if api.get('response') else None;put(ledgerpath,dict(API_receipt_sha256=sha(receipt),ledger=response_ledger(root,raw,api.get('error'))))
  return api,unseal(ledgerpath)['ledger']
 responses=list(d.glob('attempt_*_response.json'));raw=None;error=None;telemetry=None;recovered=False;began=time.perf_counter()
 if len(responses)>1:raise ValueError('multiple_responses')
 if responses:raw=read(responses[0]);recovered=True
 elif list(d.glob('attempt_*_intent.json')):error=dict(type='UncertainOperation',message='No durable response; no automatic resend')
 else:
  cm=read(root/'base/manifest.json');ctx=read(d/'manifest.json')
  if client is None:
   import os
   from google import genai
   key=os.getenv('GEMINI_API')
   if not key:raise RuntimeError('Missing GEMINI_API environment variable')
   client=genai.Client(api_key=key)
  request=dict(generation=0,seed=211,prompt_sha256=ctx['prompt_sha256'],image_sha256=cm['image_sha256'],schema_sha256=cm['response_schema_sha256'],catalog_sha256=cm['catalog_sha256'],model_settings=cm['model_settings'])
  proxy=old.engine.v2.RecordingClient(client,d,old.engine.Journal(d),request)
  generator=transport.adapter.GeminiStructuredGenerator(**cm['model_settings'],client=proxy,telemetry_enabled=True,sleep_fn=lambda _:(_ for _ in ()).throw(RuntimeError('No automatic retry allowed')))
  from thesis.llm.image_attachment import ImageAttachment
  try:generator.generate(prompt=(d/'prompt.txt').read_text(encoding='utf-8'),response_schema=read(root/'base/response_schema.json'),seed=211,attachment=ImageAttachment((root/'base/context/scene.png').read_bytes()))
  except Exception as exc:error=old.engine.v2.safe_error(exc)
  raw=proxy.last_raw;telemetry=generator.last_generate_telemetry
 if raw is not None and fault:fault('after_raw_response')
 ledger=response_ledger(root,raw,error)
 response=next(iter(d.glob('attempt_*_response.json')),None)
 known_attempt_wall=sum(read(p).get('wall_s',0.) for p in list(d.glob('attempt_*_error.json'))+list(d.glob('attempt_*_response.json')))
 api=dict(outcome='infrastructure_error' if raw is None else 'received' if ledger['processable'] else 'invalid_batch',error=error if raw is None else ledger['error'],reserved_slots=6,returned_count=ledger['received'],response=response.name if response else None,response_sha256=sha(response) if response else None,telemetry=telemetry,wall_s=known_attempt_wall+(time.perf_counter()-began if recovered else max(0.,time.perf_counter()-began-known_attempt_wall)),timing_scope='durable attempt timing plus current receipt overhead; recovered pre-client overhead remains runner overhead' if recovered else 'normal transport plus receipt overhead',finish_reason=ledger['finish_reasons'],complete_response=ledger['processable'])
 old.legacy.save(receipt,api);put(ledgerpath,dict(API_receipt_sha256=sha(receipt),ledger=ledger));return api,ledger


def attempt_metadata(root):
 rows=transport.attempt_metadata(root)
 for r in rows:
  error=r.get('error') or {};known_error=type(error.get('status_code')) is int and error['status_code']>=400
  known_error=known_error or any(x>=400 for x in r['HTTP_statuses'])
  r['uncertain']=not r['response_received'] and not known_error
  r['uncertainty_semantics']='No durable output and no confirmed terminal HTTP error: never resend automatically'
 return rows


def publish(root):
 root=Path(root);d=root/'base/generation_000';rows=[unseal(p) for p in sorted((root/'base/slots').glob('*/summary.json'))];attempts=attempt_metadata(root)
 starts=list((root/'invocations').glob('*/start.json'));unknown=[str(p.parent) for p in starts if not p.with_name('finish.json').exists()];wall=sum(unseal(p.with_name('finish.json'))['wall_s'] for p in starts if p.with_name('finish.json').exists())
 consumed=6 if attempts or (d/'api.json').exists() else 0;ledger=unseal(d/'batch_ledger.json')['ledger'] if (d/'batch_ledger.json').exists() else None
 state=dict(version=VERSION,planned=6,consumed=consumed,sealed=len(rows),pending=consumed-len(rows),unconsumed=6-consumed,wall_s=wall,attempts=attempts,API=old.engine.api_accounting(root/'base'),received_count=ledger['received'] if ledger else None,batch_processable=ledger['processable'] if ledger else None,extra_outputs=len(ledger['extra_entries']) if ledger else 0,stop=unseal(root/'stop.json') if (root/'stop.json').exists() else None,halt=unseal(root/'halt.json') if (root/'halt.json').exists() else None,unknown_invocations=unknown,physics=0,complete=0,best_J=None,decoder_calls=sum(r['decoder_calls'] for r in rows),allocated_decoder_calls=sum(unseal(p)['decoder_call_budget'] for p in root.glob('base/slots/*/encoding_start.json')),rows=rows,WT1_WT2_reopened=0)
 old.legacy.atomic_json(root/'progress.json',dict(payload=state,sha256=old.legacy.fingerprint(state)));return state


def resume(root,*,execute=False,client=None,fault=None,clock=time.perf_counter):
 root=Path(root);began=clock();m=unseal(root/'manifest.json')
 if not execute or m['technical_fake_only']!=(client is not None):raise ValueError('explicit_execute_client_mode')
 manager=root/'manager';manager.mkdir(exist_ok=True)
 with old.engine.Journal(manager)._writer(),previous.prior.previous.frozen.integrity_cache():
  for p in root.rglob('journal_pending.json'):old.engine.Journal(p.parent).recover()
  verify(root);state=publish(root)
  if state['sealed']==6 or state['halt']:return state
  if state['unknown_invocations']:put(root/'halt.json',dict(reason='uncertain_invocation_no_automatic_resend'));return publish(root)
  inv=root/'invocations'/str(time.time_ns());inv.mkdir(parents=True);put(inv/'start.json',dict(started_unix_s=time.time()))
  def available():return state['wall_s']+clock()-began<m['wall_limit_s']
  try:
   if not available():return None
   with bound(root):api,ledger=receive(root,client,fault=fault)
   d=root/'base/generation_000';old.legacy.emit(root,'batch','batch_received',API_receipt_sha256=sha(d/'api.json'),ledger_sha256=sha(d/'batch_ledger.json'))
   if fault:fault('after_response')
   if not ledger['processable']:put(root/'stop.json',dict(reason='infrastructure_error' if api['outcome']=='infrastructure_error' else 'response_contract_failed',batch_error=ledger['error'],API_receipt_sha256=sha(d/'api.json'),decoder_started=False,no_resend=True))
   for i in range(6):
    if ledger['processable'] and not available():return None
    output=root/'base/slots'/f's{i:02d}';output.mkdir(parents=True,exist_ok=True)
    if not (output/'summary.json').exists():
     if not (output/'raw.json').exists():put(output/'raw.json',ledger['slots'][i])
     raw=unseal(output/'raw.json')
     if not (output/'encoding.json').exists():
      if not ledger['processable']:
       category='infrastructure_error' if api['outcome']=='infrastructure_error' else 'input_invalid' if raw['error'] else 'not_processed_batch_rejected'
       record=dict(raw_request=raw['raw'],category=category,reason=raw['error'] or ledger['error'],batch_error=ledger['error'],admitted=False,decoder_calls=0,wall_s=0.)
      else:
       if (output/'encoding_start.json').exists():put(root/'halt.json',dict(reason='uncertain_encoding_no_automatic_redecode',slot=i));return None
       put(output/'encoding_start.json',dict(index=i,decoder_call_budget=2 if i<3 else 1,raw_sha256=sha(output/'raw.json')))
       if fault:fault('during_encoding')
       record=grouped.strict.process(raw['raw'],i,'base',unseal(root/'origin.json')['VLM']['base']['incumbent'])
      put(output/'encoding.json',record)
     record=unseal(output/'encoding.json')
     if fault:fault('after_decode')
     previous.seal(root,'base',i,output,record)
     if fault:fault('after_summary')
    old.legacy.emit(root,'slot'+str(i),'slot_sealed',index=i,summary_sha256=sha(output/'summary.json'))
    print(json.dumps(dict(slot=i,category=unseal(output/'summary.json')['category'],decoder_calls=unseal(output/'summary.json')['decoder_calls'],physics=False,J=None)),flush=True)
  finally:put(inv/'finish.json',dict(wall_s=clock()-began));publish(root)
 return publish(root)


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','resume'));p.add_argument('--root',type=Path,default=DEFAULT);p.add_argument('--execute',action='store_true');a=p.parse_args()
 with previous.prior.previous.frozen.integrity_cache():
  if a.mode=='prepare':v=prepare(a.root)
  elif a.mode=='verify':verify(a.root);v=dict(integrity='PASS')
  elif a.mode=='status':verify(a.root);v=publish(a.root)
  else:v=resume(a.root,execute=a.execute) or unseal(a.root/'progress.json')
 if 'rows' in v:v={k:value for k,value in v.items() if k not in ('rows','attempts')}
 print(json.dumps(v,indent=2))
if __name__=='__main__':main()
