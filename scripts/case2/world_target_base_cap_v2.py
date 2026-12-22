"""WT2: one Base batch, version enum + bounded output; unchanged local processing."""
from thesis.proposers.rcp_resources import source_reference_hash
import sys,json,copy,time,argparse,base64,hashlib,statistics,subprocess,importlib.metadata
from pathlib import Path
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
from google import genai as _genai
_SDK_CLIENT=_genai.Client
import world_target_smoke_v1 as previous
from thesis.llm import gemini_structured_generator as adapter
old=previous.old;read=previous.read;sha=previous.sha;unseal=previous.unseal;put=previous.put
VERSION='case2_WT2_Base_enum_output_cap_v2';SOURCE=ROOT/'results/case2/wt1';DEFAULT=ROOT/'results/case2/wt2'
CAP=4096;MAX_ATTEMPTS=2;BASE_PATHS=tuple(previous.hashes())


def hashes():return {p:source_reference_hash(p,ROOT,sha) for p in list(BASE_PATHS)+[Path(__file__).relative_to(ROOT).as_posix()]}
def snapshot():return previous.prior.previous.frozen.inventory(SOURCE)
def settings():return dict(unseal(SOURCE/'manifest.json')['model_settings'],api_max_attempts=MAX_ATTEMPTS)
def schema():
 value=copy.deepcopy(previous.model.schema());value['properties']['candidates']['items']['properties']['version']['enum']=[previous.model.common.decoder.VERSION];return value


def complexity(value):
 result=dict(nodes=0,max_depth=0,properties=0,optional_candidate_fields=0,enums=0,enum_values=0,keywords=set())
 def walk(v,depth):
  if isinstance(v,dict):
   result['nodes']+=1;result['max_depth']=max(result['max_depth'],depth);result['keywords'].update(v.keys())
   if 'properties' in v:result['properties']+=len(v['properties'])
   if 'enum' in v:result['enums']+=1;result['enum_values']+=len(v['enum'])
   for key,x in v.items():
    if key=='properties':
     for child in x.values():walk(child,depth+1)
    elif key=='items':walk(x,depth+1)
  elif isinstance(v,list):
   for x in v:walk(x,depth+1)
 walk(value,0);item=value['properties']['candidates']['items'];result['optional_candidate_fields']=len(item['properties'])-len(item['required']);result['keywords']=sorted(result['keywords']);return result


def calibration():
 scan=subprocess.run(['rg','--files','--no-ignore','results/case2','-g','attempt_*_response.json'],cwd=ROOT,capture_output=True,text=True)
 if scan.returncode not in (0,2):raise ValueError('historical_scan_failed')
 rows=[];skipped=[]
 for name in scan.stdout.splitlines():
  path=ROOT/name
  try:value=read(path)
  except (ValueError,OSError) as exc:skipped.append(dict(path=name,error=type(exc).__name__));continue
  sdk=value.get('sdk_response') or {};text=value.get('text');req=value.get('request') or {};model=sdk.get('model_version') or (req.get('model_settings') or {}).get('model')
  if model!='gemini-3.1-flash-lite' or not isinstance(text,str):continue
  try:body=json.loads(text)
  except (ValueError,TypeError):continue
  if not isinstance(body,dict) or not isinstance(body.get('candidates'),list) or len(body['candidates'])!=6:continue
  finish=[x.get('finish_reason') for x in sdk.get('candidates') or []]
  if finish!=['STOP']:continue
  tokens=(sdk.get('usage_metadata') or {}).get('candidates_token_count')
  if type(tokens) is not int:continue
  genes=all(isinstance(x,dict) and isinstance(x.get('genes'),list) and len(x['genes'])==21 for x in body['candidates'])
  rows.append(dict(path=str(path),sha256=sha(path),text_sha256=hashlib.sha256(text.encode()).hexdigest(),text_chars=len(text),output_tokens=tokens,model=model,finish_reason=finish,representation='21_genes' if genes else 'other_six_selector',JSON_six_complete=True,physical_feasibility_not_inferred=True))
 unique=list({r['sha256']:r for r in rows}.values());tokens=sorted(r['output_tokens'] for r in unique)
 if not tokens or CAP<2*tokens[-1]:raise ValueError('output_cap_requires_review_not_automatic_increase')
 groups={k:dict(receipts=sum(x['representation']==k for x in unique),max_output_tokens=max(x['output_tokens'] for x in unique if x['representation']==k)) for k in {x['representation'] for x in unique}}
 return dict(scope='All readable rg-listed Case2 attempt responses, same model, six complete JSON selectors and STOP; deduplicate receipt SHA. Not a feasibility cohort. Unreadable directories are disclosed, not silently treated as empty.',scan_exit=scan.returncode,scan_warnings=scan.stderr.splitlines(),skipped_files=skipped,listed=len(scan.stdout.splitlines()),matching_files=len(rows),unique_receipts=len(unique),token_min=tokens[0],token_median=statistics.median(tokens),token_max=tokens[-1],groups=groups,selected_max_output_tokens=CAP,margin_over_max=CAP/tokens[-1],selection_rule='Fixed4096, at least2x maximum observed complete batch; otherwise stop preparation for review',mixed_world_delta_successes_available=False,receipts=unique)


def source_audit():
 m=unseal(SOURCE/'manifest.json');assert sha(SOURCE/'manifest.json')==(SOURCE/'manifest.sha256').read_text().strip()
 for path,h in m['code_sha256'].items():assert sha(ROOT/path)==h
 for name,key in [('source_inventory.json','source_inventory_sha256'),('origin.json','origin_sha256')]:assert sha(SOURCE/name)==m[key]
 for name,h in m['context_pins'].items():assert sha(SOURCE/'context'/name)==h
 for p in SOURCE.rglob('*.json'):
  v=read(p)
  if isinstance(v,dict) and 'payload' in v and 'sha256' in v:unseal(p)
 journals=[];assert not list(SOURCE.rglob('journal_pending.json'))
 for p in SOURCE.rglob('progress.jsonl'):
  _,_,last=old.engine.Journal._prefix(None,p.read_bytes());assert last==read(p.with_name('status.json'))['last_progress'];journals.append(str(p))
 attempts=[]
 for method,arm in m['arms'].items():
  d=SOURCE/method/'generation_000';child=read(SOURCE/method/'manifest.json');assert sha(SOURCE/method/'manifest.json')==arm['manifest_sha256'];assert sha(d/'manifest.json')==arm['context_sha256']
  for key,name in [('image_sha256','context/scene.png'),('image_manifest_sha256','context/manifest.json'),('response_schema_sha256','response_schema.json'),('catalog_file_sha256','schedule_catalog.json')]:assert sha(SOURCE/method/name)==child[key]
  ctx=read(d/'manifest.json');assert sha(d/'prompt.txt')==ctx['prompt_sha256'] and sha(d/'feedback.json')==ctx['feedback_sha256']
  api=read(d/'api.json');assert unseal(d/'batch_ledger.json')['API_receipt_sha256']==sha(d/'api.json')
  if api.get('response'):assert sha(d/api['response'])==api['response_sha256']
  for p in sorted(d.glob('attempt_*_intent.json')):
   stem=p.name.replace('_intent.json','');intent=read(p);payload=d/(stem+'_payload.json');assert sha(payload)==intent['request']['SDK_payload_sha256']
   error=d/(stem+'_error.json');response=d/(stem+'_response.json');assert error.exists()!=response.exists()
   attempts.append(dict(method=method,attempt=intent['attempt'],error_code=read(error)['error'].get('status_code') if error.exists() else None,response_sha256=sha(response) if response.exists() else None,terminal='response_received' if response.exists() else 'error_received'))
 for p in SOURCE.glob('*/slots/*/summary.json'):
  for name,h in unseal(p)['artifacts'].items():assert sha(p.parent/name)==h
 raw=read(SOURCE/'base/generation_000/attempt_001_response.json');assert raw['sdk_response']['candidates'][0]['finish_reason']=='MAX_TOKENS'
 assert read(SOURCE/'base/generation_000/api.json')['outcome']=='invalid_batch'
 assert all(x['error_code']==503 for x in attempts if x['method']=='rcp')
 inv=[str(p) for p in (SOURCE/'invocations').glob('*/start.json') if not p.with_name('finish.json').exists()];assert not inv
 progress=unseal(SOURCE/'progress.json');assert progress['consumed']==progress['sealed']==18
 return dict(status='PASS',source_manifest_sha256=sha(SOURCE/'manifest.json'),attempts=attempts,journals=journals,unknown_invocations=inv,Base_finish_reason='MAX_TOKENS',Base_output_tokens=raw['sdk_response']['usage_metadata']['candidates_token_count'],Base_raw_response_sha256=sha(SOURCE/'base/generation_000/attempt_001_response.json'),RCP_statuses=[x['error_code'] for x in attempts if x['method']=='rcp'],old_slots_reopened=0)


class HTTPObserver:
 def __init__(self,root):self.root=Path(root);self.attempt=None;self.began=None
 def __call__(self,response):
  if self.attempt is None:raise ValueError('HTTP_response_without_attempt_intent')
  d=self.root/'base/generation_000';events=list(d.glob(f'http_{self.attempt:03d}_*.json'));path=d/f'http_{self.attempt:03d}_{len(events):03d}.json'
  headers={name:response.headers[name] for name in ('x-request-id','x-goog-request-id','request-id','server-timing') if name in response.headers}
  body=response.request.content
  row=dict(attempt=self.attempt,status_code=int(response.status_code),wall_to_headers_s=time.perf_counter()-self.began,request_method=response.request.method,request_body_sha256=hashlib.sha256(body).hexdigest(),request_body_bytes=len(body),request_ids_and_timing=headers,auth_headers_URL_query_and_body_not_logged=True)
  row['body_matches_offline_serialization']=hashlib.sha256(body).hexdigest()==sha(self.root/'offline_HTTP_body.json')
  put(path,row)
  old.engine.Journal(d).write('http_headers_saved',attempt=self.attempt,http_receipt=path.name,http_receipt_sha256=sha(path),status_code=row['status_code'])


def frozen_kwargs(root):
 from google.genai import types
 p=read(Path(root)/'SDK_request.json');contents=[]
 for part in p['contents']:
  if 'text' in part:contents.append(part['text'])
  else:
   b=part['inline_data'];contents.append(types.Part.from_bytes(data=base64.b64decode(b['data_base64']),mime_type=b['mime_type']))
 return dict(model=p['model'],contents=contents,config=types.GenerateContentConfig(**copy.deepcopy(p['config'])))


def offline_HTTP_body(root):
 # Use the real installed SDK serializer against an in-memory transport only.
 # This never uses the account credential, network, RecordingClient or slots.
 import httpx
 from google.genai import types
 captured=[]
 def reply(request):
  captured.append(bytes(request.content))
  return httpx.Response(200,json={'candidates':[{'content':{'parts':[{'text':'{"candidates":[]}'}],'role':'model'},'finishReason':'STOP'}],'modelVersion':'offline-mock'})
 transport=httpx.MockTransport(reply)
 client=_SDK_CLIENT(api_key='offline-placeholder-not-a-credential',http_options=types.HttpOptions(retry_options=types.HttpRetryOptions(attempts=1),client_args={'transport':transport}))
 try:client.models.generate_content(**frozen_kwargs(root))
 finally:client.close()
 if len(captured)!=1 or b'offline-placeholder-not-a-credential' in captured[0]:raise ValueError('offline_HTTP_serializer_scope')
 body=json.loads(captured[0]);cfg=body['generationConfig'];item=cfg['responseSchema']['properties']['candidates']['items']
 if cfg['maxOutputTokens']!=CAP or item['properties']['version']['enum']!=[previous.model.common.decoder.VERSION]:raise ValueError('serialized_HTTP_config_mismatch')
 if cfg['seed']!=211 or cfg['temperature']!=.8:raise ValueError('serialized_parameters_changed')
 path=Path(root)/'offline_HTTP_body.json';path.write_bytes(captured[0])
 return dict(scope='Real installed SDK serializer, httpx MockTransport, dummy credential; zero provider requests, no output candidate or consumed reservation',mock_HTTP_calls=1,real_API_calls=0,body_sha256=sha(path),body_bytes=len(captured[0]),actual_schema_complexity=complexity(cfg['responseSchema']))


@contextmanager
def bound(root):
 from google import genai
 from google.genai import types
 root=Path(root);observer=HTTPObserver(root);factory=genai.Client
 class Frozen(previous.model.Protocol):
  def __init__(self):
   super().__init__('base');self.VERSION=VERSION+'_base'
   selector=SimpleNamespace(**{k:v for k,v in vars(self.selector).items() if not k.startswith('__')});selector.__file__=self.selector.__file__;selector.settings=settings;self.selector=selector
  def schema(self,count):
   if count!=6:raise ValueError('six_slots')
   return schema()
  def prompt(self,image_manifest,count,generation,prior=None):
   if count!=6 or generation!=0:raise ValueError('one_Base_batch_only')
   return (root/'context/prompt.txt').read_text(encoding='utf-8')
 class Captured(old.legacy.common.CapturedClient):
  def generate_content(self,**kwargs):
   fixed=frozen_kwargs(root);expected=read(root/'SDK_request.json')
   if old.legacy.common.sdk_payload(fixed)!=expected:raise ValueError('SDK_payload_mismatch_no_send')
   observer.attempt=len(list(self.directory.glob('attempt_*_intent.json')));observer.began=time.perf_counter()
   return super().generate_content(**fixed)
 def configured(**kwargs):
  kwargs.setdefault('http_options',types.HttpOptions(timeout=180000,headers={'X-Server-Timeout':'180'},retry_options=types.HttpRetryOptions(attempts=1),client_args={'event_hooks':{'response':[observer]}}))
  return factory(**kwargs)
 with old.scoped(),patch.object(old.engine,'model',Frozen()),patch.object(old.engine,'code_hashes',hashes),patch.object(old.engine.v2,'RecordingClient',Captured),patch.object(genai,'Client',configured),patch.object(adapter,'TRANSIENT_STATUS_CODES',{503}):yield observer


def prepare(root,*,technical=False):
 root=Path(root).resolve();old.legacy.common.base.check_branch()
 if root.exists():raise ValueError('fresh_WT2_root_required')
 audit=source_audit();inventory=snapshot();history=calibration();root.mkdir(parents=True);(root/'context').mkdir();(root/'journal').mkdir()
 put(root/'source_audit.json',audit);put(root/'source_inventory.json',inventory);put(root/'historical_output_calibration.json',history)
 put(root/'origin.json',dict(VLM=dict(base=unseal(SOURCE/'origin.json')['VLM']['base'])))
 (root/'context/prompt.txt').write_bytes((SOURCE/'base/generation_000/prompt.txt').read_bytes());(root/'context/feedback.json').write_bytes((SOURCE/'base/generation_000/feedback.json').read_bytes())
 original=read(SOURCE/'base/generation_000/attempt_000_payload.json');planned=copy.deepcopy(original);planned['config']['responseSchema']=schema();planned['config']['maxOutputTokens']=CAP
 old.legacy.save(root/'SDK_request.json',planned)
 if old.legacy.common.sdk_payload(frozen_kwargs(root))!=planned:raise ValueError('offline_SDK_roundtrip_failed')
 offline=offline_HTTP_body(root);put(root/'offline_serialization.json',offline)
 with bound(root):child=old.engine.prepare(root/'base',SOURCE/'base/context/scene.png',SOURCE/'base/context/manifest.json',batch_size=6,generations=1,seed=211)
 d=root/'base/generation_000';d.mkdir();(d/'prompt.txt').write_bytes((root/'context/prompt.txt').read_bytes());(d/'feedback.json').write_bytes((root/'context/feedback.json').read_bytes())
 ctx=read(SOURCE/'base/generation_000/manifest.json');ctx['parent_manifest_sha256']=sha(root/'base/manifest.json');old.legacy.save(d/'manifest.json',ctx)
 unenum=copy.deepcopy(schema());del unenum['properties']['candidates']['items']['properties']['version']['enum'];assert unenum==read(SOURCE/'base/response_schema.json')
 differences=[dict(path='/config/responseSchema/properties/candidates/items/properties/version/enum',before=None,after=[previous.model.common.decoder.VERSION]),dict(path='/config/maxOutputTokens',before=None,after=CAP)]
 put(root/'SDK_request_diff.json',dict(reference=str(SOURCE/'base/generation_000/attempt_000_payload.json'),reference_sha256=sha(SOURCE/'base/generation_000/attempt_000_payload.json'),changes=differences,scope='Exact SDK arguments, not claimed HTTP wire bytes. HTTP hook records actual request-body hash/status at runtime; credentials never logged.'))
 contract=dict(version=VERSION,technical_fake_only=technical,source_root=str(SOURCE),source_manifest_sha256=audit['source_manifest_sha256'],source_inventory_sha256=sha(root/'source_inventory.json'),source_audit_sha256=sha(root/'source_audit.json'),history_calibration_sha256=sha(root/'historical_output_calibration.json'),origin_sha256=sha(root/'origin.json'),SDK_request_sha256=sha(root/'SDK_request.json'),SDK_request_diff_sha256=sha(root/'SDK_request_diff.json'),offline_HTTP_body_sha256=sha(root/'offline_HTTP_body.json'),offline_serialization_sha256=sha(root/'offline_serialization.json'),child_manifest_sha256=sha(root/'base/manifest.json'),generation_context_sha256=sha(d/'manifest.json'),prompt_sha256=sha(root/'context/prompt.txt'),feedback_sha256=sha(root/'context/feedback.json'),code_sha256=hashes(),SDK_version=importlib.metadata.version('google-genai'),httpx_version=importlib.metadata.version('httpx'),planned_slots=6,maximum_logical_batches=1,maximum_HTTP_attempts=2,retry='One retry only on confirmed HTTP503, backoff15s; no400/504/429 or uncertain-send retry; no JSON/MAX_TOKENS retry; SDK attempts1',max_output_tokens=CAP,output_cap_reason='4096 exceeds2x maximum complete historical batch; unlike WT1, early termination remains explicit and never substituted',schema_complexity=complexity(schema()),schema_change='Only version enum; existing optional fields not enlarged; strict parser/inverse/decoder/evaluator/accounting unchanged',model_settings=child['model_settings'],generation_seed=211,planning_seed=7,physical_budget_reference_s=[120,600,1800],maximum_physical_evaluations=0,maximum_decoder_calls=9,wall_limit_s=900,wall_policy='Cooperative across resumes; stop starting new batch/slot after actual elapsed limit; in-flight180s request/bounded decode may finish; not a hard deadline',HTTP_timeout_s=180,server_timeout_s=180,maximum_transport_allowance_s=375,retains=['SDK payload and hashes','actual HTTP status/request-body hash when hook runs, missing explicitly otherwise','SDK raw text/parsed response, finish_reason, model_version and usage tokens','slot raw request, desired world target, genes, ordinary decoded poses/errors, gate and summary'],old_WT1_slots_reopened=0,source='New six reservations; not replacement of WT1. Same frozen Base prompt/feedback/PNG/model/temperature/seed; two body changes jointly tested; no single-change causal conclusion.',no_RCP_GA_or_physics=True)
 put(root/'manifest.json',contract);(root/'manifest.sha256').write_text(sha(root/'manifest.json')+'\n');verify(root);return publish(root)


def verify(root):
 root=Path(root);m=unseal(root/'manifest.json')
 if m['SDK_version']!=importlib.metadata.version('google-genai') or m['httpx_version']!=importlib.metadata.version('httpx'):raise ValueError('SDK_HTTP_version_changed_before_send')
 if sha(root/'manifest.json')!=(root/'manifest.sha256').read_text().strip() or m['version']!=VERSION or m['code_sha256']!=hashes():raise ValueError('WT2_manifest_code_changed')
 for name,key in [('source_inventory.json','source_inventory_sha256'),('source_audit.json','source_audit_sha256'),('historical_output_calibration.json','history_calibration_sha256'),('origin.json','origin_sha256'),('SDK_request.json','SDK_request_sha256'),('SDK_request_diff.json','SDK_request_diff_sha256'),('offline_HTTP_body.json','offline_HTTP_body_sha256'),('offline_serialization.json','offline_serialization_sha256')]:
  if sha(root/name)!=m[key]:raise ValueError('WT2_provenance_changed')
 if snapshot()!=unseal(root/'source_inventory.json'):raise ValueError('WT1_changed')
 if (root/'rcp').exists() or (root/'ga').exists():raise ValueError('Base_only_smoke')
 for name,key in [('prompt.txt','prompt_sha256'),('feedback.json','feedback_sha256')]:
  if sha(root/'context'/name)!=m[key] or (root/'context'/name).read_bytes()!=(SOURCE/'base/generation_000'/name).read_bytes():raise ValueError('frozen_context_changed')
 d=root/'base/generation_000'
 if sha(root/'base/manifest.json')!=m['child_manifest_sha256'] or sha(d/'manifest.json')!=m['generation_context_sha256']:raise ValueError('child_manifest_changed')
 with bound(root):old.engine.verified(root/'base')
 if old.legacy.common.sdk_payload(frozen_kwargs(root))!=read(root/'SDK_request.json'):raise ValueError('SDK_request_changed')
 planned=read(root/'SDK_request.json')
 if [p['text'] for p in planned['contents'] if 'text' in p]!=[(root/'context/prompt.txt').read_text(encoding='utf-8')]:raise ValueError('SDK_prompt_changed')
 images=[p['inline_data'] for p in planned['contents'] if 'inline_data' in p]
 if len(images)!=1 or hashlib.sha256(base64.b64decode(images[0]['data_base64'])).hexdigest()!=sha(root/'base/context/scene.png'):raise ValueError('SDK_image_changed')
 if planned['config']['responseSchema']!=read(root/'base/response_schema.json') or planned['config']['maxOutputTokens']!=CAP:raise ValueError('SDK_schema_or_cap_changed')
 for p in d.glob('attempt_*_intent.json'):
  payload=p.with_name(p.name.replace('_intent.json','_payload.json'));h=read(p)['request']['SDK_payload_sha256']
  if sha(payload)!=h or h!=m['SDK_request_sha256']:raise ValueError('SDK_retry_payload_drift')
 if len(list(d.glob('attempt_*_intent.json')))>2:raise ValueError('HTTP_attempt_cap')
 if (d/'api.json').exists():
  api=read(d/'api.json')
  if api.get('response') and sha(d/api['response'])!=api['response_sha256']:raise ValueError('raw_response_changed')
  if (d/'batch_ledger.json').exists() and unseal(d/'batch_ledger.json')['API_receipt_sha256']!=sha(d/'api.json'):raise ValueError('API_ledger_changed')
 for p in (root/'base/slots').glob('*/summary.json'):
  row=unseal(p)
  if row['physics_executed'] or any(row[k] is not None for k in ('M','A','J')):raise ValueError('physics_or_scoring_forbidden')
  for name,h in row['artifacts'].items():
   if sha(p.parent/name)!=h:raise ValueError('slot_changed')
 for p in root.rglob('progress.jsonl'):
  if p.with_name('journal_pending.json').exists():raise ValueError('explicit_journal_recovery_required')
  _,_,last=old.engine.Journal._prefix(None,p.read_bytes())
  if last!=read(p.with_name('status.json'))['last_progress']:raise ValueError('journal_changed')
  for line in p.read_bytes().splitlines():
   e=json.loads(line)
   if e['kind']=='slot_sealed' and sha(root/'base/slots'/('s'+str(e['index']).zfill(2))/'summary.json')!=e['summary_sha256']:raise ValueError('slot_event_binding')
   if e['kind']=='batch_received' and (sha(d/'api.json')!=e['API_receipt_sha256'] or sha(d/'batch_ledger.json')!=e['ledger_sha256']):raise ValueError('batch_event_binding')
   if e['kind']=='http_headers_saved' and sha(p.parent/e['http_receipt'])!=e['http_receipt_sha256']:raise ValueError('HTTP_event_binding')
 if sum(unseal(p)['decoder_call_budget'] for p in root.glob('base/slots/*/encoding_start.json'))>9:raise ValueError('decoder_allocation_cap')
 return m


def attempt_metadata(root):
 d=Path(root)/'base/generation_000';out=[]
 for p in sorted(d.glob('attempt_*_intent.json')):
  i=read(p)['attempt'];error=d/f'attempt_{i:03d}_error.json';response=d/f'attempt_{i:03d}_response.json';http=[unseal(p) for p in sorted(d.glob(f'http_{i:03d}_*.json'))]
  raw=read(response) if response.exists() else None;sdk=(raw or {}).get('sdk_response') or {}
  out.append(dict(attempt=i,HTTP_statuses=[v['status_code'] for v in http],HTTP_receipt_source='actual httpx response hook' if http else 'not recorded; no200 inferred',HTTP_body_matches_offline=[x['body_matches_offline_serialization'] for x in http],error=read(error)['error'] if error.exists() else None,response_received=raw is not None,response_sha256=sha(response) if raw else None,finish_reason=[x.get('finish_reason') for x in sdk.get('candidates') or []],usage=sdk.get('usage_metadata'),response_id=sdk.get('response_id'),model_version=sdk.get('model_version'),wall_s=raw.get('wall_s') if raw else read(error)['wall_s'] if error.exists() else None,uncertain=not raw and not error.exists()))
 return out


def publish(root):
 root=Path(root);d=root/'base/generation_000';rows=[unseal(p) for p in sorted((root/'base/slots').glob('*/summary.json'))];attempts=attempt_metadata(root)
 starts=list((root/'invocations').glob('*/start.json'));unknown=[str(p.parent) for p in starts if not p.with_name('finish.json').exists()];wall=sum(unseal(p.with_name('finish.json'))['wall_s'] for p in starts if p.with_name('finish.json').exists())
 consumed=6 if (d/'api.json').exists() or attempts else 0
 state=dict(version=VERSION,planned=6,consumed=consumed,sealed=len(rows),pending=consumed-len(rows),unconsumed=6-consumed,wall_s=wall,API=old.engine.api_accounting(root/'base'),attempts=attempts,unknown_invocations=unknown,halt=unseal(root/'halt.json') if (root/'halt.json').exists() else None,physics=0,complete=0,best_J=None,decoder_calls=sum(r['decoder_calls'] for r in rows),allocated_decoder_calls=sum(unseal(p)['decoder_call_budget'] for p in root.glob('base/slots/*/encoding_start.json')),rows=rows,extra_outputs=len(unseal(d/'batch_ledger.json')['ledger']['extra_entries']) if (d/'batch_ledger.json').exists() else 0,WT1_reopened=0)
 old.legacy.atomic_json(root/'progress.json',dict(payload=state,sha256=old.legacy.fingerprint(state)));return state


def resume(root,*,execute=False,client=None,sleep_fn=time.sleep,fault=None,clock=time.perf_counter):
 root=Path(root);began=clock();m=unseal(root/'manifest.json')
 if not execute or m['technical_fake_only']!=(client is not None):raise ValueError('explicit_execute_and_client_mode_required')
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
   d=root/'base/generation_000'
   with bound(root):api=old.legacy.common._original_generate(root/'base',d,read(d/'manifest.json'),read(root/'base/manifest.json'),client,sleep_fn)
   ledgerpath=d/'batch_ledger.json'
   if not ledgerpath.exists():
    if api['outcome']=='infrastructure_error':ledger=dict(reserved_slots=6,received=0,count_match=False,error=api.get('error'),extra_entries=[],slots=[dict(index=i,raw=None,error='infrastructure_error') for i in range(6)])
    else:
     raw=read(d/api['response']);ledger=previous.model.ledger(raw.get('text') or json.dumps(raw.get('parsed')))
    put(ledgerpath,dict(API_receipt_sha256=sha(d/'api.json'),ledger=ledger))
   ledger=unseal(ledgerpath)['ledger'];old.legacy.emit(root,'batch','batch_received',API_receipt_sha256=sha(d/'api.json'),ledger_sha256=sha(ledgerpath))
   if fault:fault('after_response')
   for i in range(6):
    if not available():return None
    output=root/'base/slots'/f's{i:02d}';output.mkdir(parents=True,exist_ok=True)
    if not (output/'summary.json').exists():
     if not (output/'raw.json').exists():put(output/'raw.json',ledger['slots'][i])
     raw=unseal(output/'raw.json')
     if not (output/'encoding.json').exists():
      if (output/'encoding_start.json').exists():put(root/'halt.json',dict(reason='uncertain_encoding_no_automatic_redecode',slot=i));return None
      put(output/'encoding_start.json',dict(index=i,decoder_call_budget=2 if i<3 else 1,raw_sha256=sha(output/'raw.json')))
      if fault:fault('during_encoding')
      record=dict(raw_request=raw['raw'],category='infrastructure_error' if raw['error']=='infrastructure_error' else 'input_invalid',reason=raw['error'],admitted=False,decoder_calls=0,wall_s=0.) if raw['error'] else previous.model.process(raw['raw'],i,'base',unseal(root/'origin.json')['VLM']['base']['incumbent'])
      put(output/'encoding.json',record)
     record=unseal(output/'encoding.json')
     if fault:fault('after_decode')
     previous.seal(root,'base',i,output,record)
     if fault:fault('after_summary')
    old.legacy.emit(root,'slot'+str(i),'slot_sealed',index=i,summary_sha256=sha(output/'summary.json'))
    print(json.dumps(dict(slot=i,category=unseal(output/'summary.json')['category'],physics=False,J=None)),flush=True)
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
