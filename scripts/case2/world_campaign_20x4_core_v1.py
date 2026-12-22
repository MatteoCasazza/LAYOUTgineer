"""Opt-in 20x4 core; unchanged WN10S3 physics and independent Random proposals."""
import argparse,base64,copy,hashlib,importlib.metadata,json,math,os,sys,time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import evaluate_world_groups_twelve_v1 as physical
from thesis.experiments import world_campaign_four_normalized_v1 as model
from thesis.experiments import ga_case1_configurable_v1 as ga
from journal_windows_v2 import Journal,atomic_json
VERSION='case2_world_campaign_20x4_core_v1';DEFAULT=ROOT/'results/case2/wf20'
METHODS=('random','ga','base','rcp');BATCHES=dict.fromkeys(METHODS,4);N=20;SEED=1707
GA_CONFIG=ga.Config()
api,pilot=physical.api,physical.pilot;read,sha,unseal,fp=physical.read,physical.sha,physical.unseal,physical.fingerprint
transport=physical.source.transport
IMAGE=ROOT/'results/case2/wt3/base/context'
SETTINGS=dict(model='gemini-3.1-flash-lite',temperature=.8,api_max_attempts=2,api_retry_seconds=5.)
PROTECTED=('s5','s5c1','sv2','wt1','wt2','wt3','wt3r','wte1','wg1','wg1b1','wn10s3','wn10s3_admin_archive_v2_20261031','wn10s3_rcp_storage_v3_20261031')

def put(p,v):api.seal(Path(p),v)
def hashcode():
 h=physical.hashes()
 for p in (Path(__file__),Path(model.__file__),Path(ga.__file__),Path(model.previous.__file__),Path(model.grouped.__file__),Path(model.strict.__file__)):
  h[str(p.resolve())]=sha(p)
 return h

def verify_runtime(root,m):
 if m['code_sha256']!=hashcode() or fp(m['physical_inputs'])!=fp(physical.physical_inputs()) or fp(m['validator'])!=fp(pilot.validator_contract()):raise ValueError('runtime_inputs_changed_before_new_work')
 if sha(ROOT/'results/case2/wn10s3/manifest.json')!=m['physical_baseline']['manifest_sha256']:raise ValueError('WN10S3_manifest_changed')
 for n,h in m['artifact_sha256'].items():
  if sha(Path(root)/n)!=h:raise ValueError('frozen_input_changed_before_new_work')

def protected():
 return {name:{p.name:sha(p) for p in (ROOT/'results/case2'/name).iterdir() if p.is_file() and p.name in ('manifest.json','manifest.sha256','progress.json','report.json','state.json')} for name in PROTECTED}

def directory(root,m,g,i=None):
 p=Path(root)/m/f'generation_{g:03d}'
 return p if i is None else p/f'slot_{i:03d}'

def rows(root,method):return [unseal(p) for p in sorted((Path(root)/method).glob('generation_*/slot_*/summary.json'))]

def proof(root,row):
 output=directory(root,row['method'],row['generation'],row['index']);child=output/'evaluation'
 if not row.get('complete') or not row.get('continuous_replay_PASS'):raise ValueError('verified_complete_required')
 if unseal(output/'summary.json')!=row:raise ValueError('own_summary_changed')
 compact=next(child.glob('0000_*/compact_000.json'));p=unseal(compact);meta=p['metadata'];replay=meta.get('continuous_replay') or {};rp=Path(replay.get('compact_path',''))
 if not rp.resolve().is_relative_to(child.resolve()) or sha(rp)!=replay['compact_sha256'] or meta['input_candidate_sha256']!=row['candidate_sha256']:raise ValueError('own_replay_proof')
 cp=compact.parent/'checkpoint_v2/manifest.json';canonical,_,_=physical.engine.HandoffHomePolicy().compile(meta['input_candidate']);header=pilot.store.read(cp,read(cp)['payload']['identity'],canonical['schedule']['actions'])
 if header['state']!=replay['state']:raise ValueError('incumbent_final_state')
 value=dict(meta,actions=header['history_summary']['actions']);physical.engine.score(value,pilot.model.area(meta['input_candidate']['layout'])['area_m2'])
 if any(meta[k]!=row[k] for k in ('M','A','J')):raise ValueError('incumbent_metrics')
 parks=[a for a in value['actions'] if a['kind']=='parking' and a['status']=='pass']
 return dict(parking_count=len(parks),handoff_count=sum(bool(a.get('handoff')) for a in parks),parking_duration_simulated_s=sum(a['duration_s'] for a in parks),actions=parks,provenance={str(p):sha(p) for p in (output/'summary.json',compact,cp,rp)})

def feedback(root,method,g):
 own=[r for r in rows(root,method) if r['generation']<g]
 if any(r['method']!=method for r in own):raise ValueError('foreign_feedback')
 complete=[r for r in own if r.get('complete') and r.get('continuous_replay_PASS')]
 best=min(complete,key=lambda r:(r['J'],r['generation'],r['index'],r['candidate_sha256'])) if complete else None
 incumbent=None
 if best:
  evidence=proof(root,best);encoded=unseal(directory(root,method,best['generation'],best['index'])/'encoding.json')
  incumbent=dict(slot_id=best['slot_id'],method=method,generation=best['generation'],index=best['index'],candidate_sha256=best['candidate_sha256'],genotype_sha256=best['genotype_sha256'],selector=best['genotype'],decoded_world_selector=dict(layout=encoded['candidate']['layout'],order_id=best['genotype']['order_id']),M=best['M'],A=best['A'],J=best['J'],J_components=dict(M=.5*best['M']/pilot.model.M0,A=.5*best['A']/pilot.model.A0),parking_handoff=evidence,source_result_sha256=sha(directory(root,method,best['generation'],best['index'])/'summary.json'))
  model.strict.validate_incumbent(incumbent,method)
 outcomes=[]
 for r in own:
  if r['generation']!=g-1:continue
  outcomes.append({k:copy.deepcopy(r.get(k)) for k in ('slot_id','candidate_sha256','category','first_stop','completed_action_ids','endpoint_generation','first_measured_collision','geometry_unresolved_observation','collision_scope','necessary_certificate','reason','genotype','world_target_observation','duplicate_of','genotype_duplicate_of','M','A','J','native_wall_s','controller_wall_s')})
 return dict(version=VERSION+':own_feedback_v1',source='own_previous_generation_plus_own_cumulative_verified_best',best_cumulative=incumbent,best=incumbent,outcomes=outcomes,observed_selectors=[dict(slot_id=r['slot_id'],genotype=r.get('genotype'),candidate_sha256=r.get('candidate_sha256'),duplicate_of=r.get('duplicate_of')) for r in own],meaning='Necessary rejection, zero qualified FK, measured branch collision, unresolved geometry and search inconclusive remain distinct. Incomplete M/A/J are null; no inference of physical impossibility from a timeout.')

def offline_body(d):
 import httpx
 from google.genai import types
 captured=[]
 def respond(request):captured.append(bytes(request.content));return httpx.Response(200,json={'candidates':[{'content':{'parts':[{'text':'{}'}]},'finishReason':'STOP'}]})
 client=transport._SDK_CLIENT(api_key='offline-placeholder-not-a-credential',http_options=types.HttpOptions(retry_options=types.HttpRetryOptions(attempts=1),client_args={'transport':httpx.MockTransport(respond)}))
 try:client.models.generate_content(**transport.frozen_kwargs(d))
 finally:client.close()
 if len(captured)!=1:raise ValueError('SDK_mock_single_request')
 (d/'offline_HTTP_body.json').write_bytes(captured[0]);body=json.loads(captured[0]);cfg=body['generationConfig']
 if cfg['maxOutputTokens']!=4096 or cfg['temperature']!=.8:raise ValueError('SDK_cap_temperature')
 for name,array in cfg['responseSchema']['properties'].items():
  count=2 if len(cfg['responseSchema']['properties'])==2 else 4
  if model.grouped.SDK_array_bound(array,'minItems')!=count or model.grouped.SDK_array_bound(array,'maxItems')!=count or set(array['items']['required'])!=set(array['items']['properties']):raise ValueError('SDK_required_cardinality')
 put(d/'serialization.json',dict(real_API_calls=0,transport='httpx.MockTransport',HTTP_body_sha256=sha(d/'offline_HTTP_body.json'),body_bytes=len(captured[0]),complexity=model.grouped.complexity(cfg['responseSchema'])))

def context(root,method,g):
 root=Path(root);d=directory(root,method,g)
 if (d/'context.json').exists():return unseal(d/'context.json')
 d.mkdir(parents=True,exist_ok=True);f=feedback(root,method,g);put(d/'feedback.json',f);files=['feedback.json']
 if method in ('base','rcp'):
  text=model.prompt(method,read(root/'context/manifest.json'),g,f);(d/'prompt.txt').write_text(text,encoding='utf-8');schema=model.schema(f['best_cumulative'] is not None);put(d/'schema.json',schema)
  payload=copy.deepcopy(read(root/'SDK_template.json'));payload['contents'][0]['text']=text;payload['config'].update(seed=SEED+g,maxOutputTokens=4096,responseSchema=schema);atomic_json(d/'SDK_request.json',payload);offline_body(d);files+=['prompt.txt','schema.json','SDK_request.json','offline_HTTP_body.json','serialization.json']
 c=dict(method=method,generation=g,seed=SEED+g,slots=BATCHES[method],previous_sha256=fp([r for r in rows(root,method) if r['generation']<g]),has_best=f['best_cumulative'] is not None,artifacts={n:sha(d/n) for n in files});put(d/'context.json',c);return c

def prepare(root,technical=False):
 root=Path(root).resolve();transport.old.legacy.common.base.check_branch()
 if root.exists():raise ValueError('fresh_root_required')
 if any(root.is_relative_to((ROOT/'results/case2'/name).resolve()) for name in PROTECTED):raise ValueError('historical_root_protected')
 if GA_CONFIG.population!=4:raise ValueError('protocol_requires_population4')
 root.mkdir(parents=True);(root/'context').mkdir();(root/'journal').mkdir()
 for n in ('scene.png','manifest.json'):(root/'context'/n).write_bytes((IMAGE/n).read_bytes())
 # Only a transport template/image are reused. No historical prompt, selector, incumbent or result is loaded.
 template=read(ROOT/'results/case2/wt3/SDK_request.json');template['contents'][0]['text']='';template['config'].update(seed=SEED,maxOutputTokens=4096,responseSchema=model.schema(False));atomic_json(root/'SDK_template.json',template)
 baseline=unseal(ROOT/'results/case2/wn10s3/manifest.json')
 if fp(physical.physical_inputs())!=fp(baseline['physical_inputs']) or fp(pilot.validator_contract())!=fp(baseline['validator']):raise ValueError('WN10S3_physical_contract_changed')
 if template['model']!=SETTINGS['model'] or template['config']['temperature']!=SETTINGS['temperature']:raise ValueError('model_changed')
 put(root/'protected.json',protected());put(root/'catalog.json',model.strict.common.decoder.old.inputs()[1])
 contexts={}
 for method in METHODS:context(root,method,0);contexts[method]=sha(directory(root,method,0)/'context.json')
 base=(directory(root,'base',0)/'prompt.txt').read_text(encoding='utf-8');rcp=(directory(root,'rcp',0)/'prompt.txt').read_text(encoding='utf-8')
 if model.strict.strip_rcp(rcp)!=base or 'Start without any supplied source layout' not in base:raise ValueError('g0_parity_or_no_best')
 m=dict(version=VERSION,N=N,batches=BATCHES,slots={m:N*BATCHES[m] for m in METHODS},planned=320,first_iteration_slots=16,method_execution_order=list(METHODS),generation_seed=SEED,generation_seeds=list(range(SEED,SEED+N)),planning_seed=7,technical_fake_only=technical,validator=pilot.validator_contract(),preflight=physical.common.reach.contract(),physical_inputs=physical.physical_inputs(),timing_profile=read(ROOT/'src/thesis/configs/case2_timing_profile_v1.json'),evaluator='HandoffCase2Evaluator',handoff_policy=physical.engine.HandoffHomePolicy().descriptor(),objective=dict(M0=pilot.model.M0,A0=pilot.model.A0,weights=[.5,.5],clamping=False,complete_replay_only=True),GA_config=vars(GA_CONFIG),GA=GA_CONFIG.descriptor(),decoder_contract=model.strict.common.decoder.contract(),decoder_metadata_note='Inherited selection_version in decoder metadata is not the active GA rule; active GA Case1 selection/pop4 is separately pinned, traced and tested.',image_prompt_metadata='Allowlisted visual metadata/hashes only; full image manifest candidate/readbacks/task_frames/results never enter the prompt. PNG unchanged.',physical_baseline=dict(root='results/case2/wn10s3',manifest_sha256=sha(ROOT/'results/case2/wn10s3/manifest.json'),imported_proposals=0),model_settings=SETTINGS,output_cap=4096,HTTP_timeout_s=180,server_timeout_s=180,SDK_attempts=1,maximum_logical_API_requests=40,maximum_HTTP_attempts=80,retry='At most one retry only on confirmed HTTP503, delay5s. Never retry400,504, transport exception or uncertain send. Raw/durable response reused. Interruption before retry never restarts a logical request.',allocated_physical_search_s=576000,wall_limit_s=432000,wall='Cooperative aggregate operational wall across methods/resumes, excluding idle; stop before new API/decode/physical entry. In-flight evaluation may exceed; not a hard120h deadline. Unknown invocation wall halts.',first_iteration_review='All16 terminal, four-method integrity, API raw/JSON/cardinality and accounting; no feasibility/J threshold. No g1 without sealed PASS.',response_contract=model.VERSION,feedback_version=VERSION+':own_feedback_v1',history_imported=False,initial_best=None,initial_genotype=None,no_cache=True,duplicates='Consume slot and receive independent cold evaluation if admitted; no replacement',partial_JSON='Archive entire response/extras. Batch contract failure seals four without decoding; parsed valid slots in rejected batch are not_processed_batch_rejected. Extras are consumed overflow proposals outside the320 planned slots, separately counted; no replacement or physical evaluation. Cardinality failure blocks first review.',uncertain='No automatic resend/redecode/physical retry. Unfinished invocations halt for explicit versioned recovery. Durable outputs recovered, never recomputed.',code_sha256=hashcode(),g0_contexts=contexts,artifact_sha256={n:sha(root/n) for n in ('context/scene.png','context/manifest.json','catalog.json','SDK_template.json','protected.json')},SDK_version=importlib.metadata.version('google-genai'),api_cost='Measured tokens/attempts/HTTP receipts; billed USD null unless supplied by provider, no invented price')
 put(root/'manifest.json',m);Journal(root/'journal').write('preregistered',event_key='prepared',planned=320);verify(root);atomic_json(root/'progress.json',status(root));return m

def status(root):
 root=Path(root);m=unseal(root/'manifest.json');wall=sum(unseal(p)['wall_s'] for p in root.glob('invocations/*/finish.json'));out={}
 for method in METHODS:
  rr=rows(root,method);reserved=[unseal(p) for p in (root/method).glob('generation_*/reserved.json')];consumed=sum(r['count'] for r in reserved) if method in ('base','rcp') else len(list((root/method).glob('generation_*/slot_*/raw.json')));intents=list((root/method).glob('generation_*/attempt_*_intent.json'));responses=list((root/method).glob('generation_*/attempt_*_response.json'));complete=[r for r in rr if r.get('complete')];tokens={}
  for p in responses:
   for k,v in (read(p).get('sdk_response',{}).get('usage_metadata') or {}).items():
    if type(v) in (int,float):tokens[k]=tokens.get(k,0)+v
  out[method]=dict(planned=N*BATCHES[method],consumed=consumed,sealed=len(rr),pending=consumed-len(rr),unconsumed=N*BATCHES[method]-consumed,physical_entries=len(list((root/method).glob('generation_*/slot_*/physical_started.json'))),complete=len(complete),best_J=min((r['J'] for r in complete),default=None),API_logical=len(list((root/method).glob('generation_*/api_reserved.json'))),API_attempts=len(intents),API_responses=len(responses),API_tokens=tokens,API_wall_s=sum(read(p).get('wall_s',0) for p in list((root/method).glob('generation_*/attempt_*_response.json'))+list((root/method).glob('generation_*/attempt_*_error.json'))),native_wall_s=sum(r.get('native_wall_s',0) for r in rr),raw_proposals_bound=len(list((root/method).glob('generation_*/slot_*/raw.json'))),overflow_proposals_consumed=sum(len(unseal(p).get('extra_entries',[])) for p in (root/method).glob('generation_*/ledger.json')),category_counts={k:sum(r['category']==k for r in rr) for k in sorted({r['category'] for r in rr})},wall_s=sum(unseal(p)['wall_s'] for p in root.glob('invocations/*/finish.json') if unseal(p.with_name('start.json'))['method']==method),billed_USD=None)
 return dict(iterations=iteration_summary(root),version=VERSION,planned=320,consumed=sum(x['consumed'] for x in out.values()),sealed=sum(x['sealed'] for x in out.values()),methods=out,wall_s=wall,review=unseal(root/'review.json') if (root/'review.json').exists() else None,halt=unseal(root/'halt.json') if (root/'halt.json').exists() else None,unknown_invocations=[str(p.parent) for p in root.glob('invocations/*/start.json') if not p.with_name('finish.json').exists()])

def iteration_summary(root):
 out=[]
 for method in METHODS:
  own=rows(root,method)
  for g in range(N):
   current=[r for r in own if r['generation']==g]
   cc=[r for r in current if r.get('complete') and r.get('continuous_replay_PASS')]
   past=[r for r in own if r['generation']<=g and r.get('complete') and r.get('continuous_replay_PASS')]
   best=lambda rr:min(rr,key=lambda r:(r['J'],r['generation'],r['index'])) if rr else None
   a,b=best(cc),best(past)
   out.append(dict(method=method,generation=g,iteration=g+1,planned=4,sealed=len(current),iteration_complete=len(current)==4,best_iteration_J=a['J'] if a else None,best_iteration_id=a['slot_id'] if a else None,best_cumulative_J=b['J'] if b else None,best_cumulative_id=b['slot_id'] if b else None))
 return out


def verify(root):
 root=Path(root);m=unseal(root/'manifest.json')
 if m['version']!=VERSION or m['N']!=20 or m['planned']!=320 or m['code_sha256']!=hashcode():raise ValueError('campaign_code_integrity')
 if ga.Config(**m['GA_config']).population!=BATCHES['ga'] or ga.Config(**m['GA_config']).descriptor()!=m['GA']:raise ValueError('GA_configuration_mismatch')
 if m['batches']!=BATCHES or m['slots']!=dict.fromkeys(METHODS,80) or m['generation_seeds']!=list(range(SEED,SEED+N)):raise ValueError('campaign_budget_mismatch')
 if m['SDK_version']!=importlib.metadata.version('google-genai') or fp(m['physical_inputs'])!=fp(physical.physical_inputs()) or fp(m['validator'])!=fp(pilot.validator_contract()):raise ValueError('runtime_inputs_changed')
 if unseal(root/'protected.json')!=protected():raise ValueError('historical_identity_changed')
 if sha(ROOT/'results/case2/wn10s3/manifest.json')!=m['physical_baseline']['manifest_sha256']:raise ValueError('WN10S3_manifest_changed')
 for n,h in m['artifact_sha256'].items():
  if sha(root/n)!=h:raise ValueError('frozen_input_changed')
 for method in METHODS:
  if sha(directory(root,method,0)/'context.json')!=m['g0_contexts'][method]:raise ValueError('initial_context_changed')
  for p in (root/method).glob('generation_*/context.json'):
   c=unseal(p)
   for n,h in c['artifacts'].items():
    if sha(p.parent/n)!=h:raise ValueError('context_changed')
   previous=[r for r in rows(root,method) if r['generation']<c['generation']]
   if fp(previous)!=c['previous_sha256']:raise ValueError('feedback_history_changed')
  for p in (root/method).glob('generation_*/slot_*/summary.json'):
   row=unseal(p)
   if not row.get('complete') and any(row.get(k) is not None for k in ('M','A','J')):raise ValueError('incomplete_J')
   for n,h in row['artifacts'].items():
    if sha(p.parent/n)!=h:raise ValueError('slot_artifact_changed')
  for p in (root/method).glob('generation_*/slot_*/encoding.json'):
   e=unseal(p)
   if e.get('genotype') is not None and fp(e['genotype'])!=e['genotype_sha256']:raise ValueError('genotype_integrity')
   if e.get('candidate') is not None and fp(e['candidate'])!=e['candidate_sha256']:raise ValueError('candidate_integrity')
  for p in (root/method).glob('generation_*/api.json'):
   value=unseal(p)
   if value.get('response_sha256') and sha(next(p.parent.glob('attempt_*_response.json')))!=value['response_sha256']:raise ValueError('raw_response_changed')
   if len(list(p.parent.glob('attempt_*_intent.json')))>2:raise ValueError('HTTP_attempt_cap')
  for p in (root/method).glob('generation_*/attempt_*_intent.json'):
   value=read(p);payload=p.with_name(p.name.replace('_intent.json','_payload.json'))
   if sha(payload)!=value['request']['SDK_payload_sha256'] or sha(payload)!=sha(p.parent/'SDK_request.json'):raise ValueError('API_payload_changed')
 for p in root.rglob('progress.jsonl'):
  if p.with_name('journal_pending.json').exists():raise ValueError('journal_recovery_required')
  _,_,last=Journal._prefix(None,p.read_bytes())
  if last!=read(p.with_name('status.json'))['last_progress']:raise ValueError('journal_changed')
 return m


def receive(root,method,g,client=None,sleep_fn=time.sleep):
 root=Path(root);d=directory(root,method,g);ctx=unseal(d/'context.json');best=unseal(d/'feedback.json')['best_cumulative']
 if (d/'api.json').exists():return unseal(d/'api.json'),unseal(d/'ledger.json')
 responses=sorted(d.glob('attempt_*_response.json'));intents=list(d.glob('attempt_*_intent.json'));raw=None;error=None
 if len(responses)>1:raise ValueError('multiple_successful_responses')
 if responses:raw=read(responses[0])
 elif intents:error=dict(type='UncertainOrInterruptedOperation',message='No durable response. No automatic resend or restarted retry budget.')
 else:
  from google import genai
  from google.genai import types
  observer=Observer(d);own_client=client is None
  if client is None:
   key=os.getenv('GEMINI_API')
   if not key:raise RuntimeError('GEMINI_API is not available; no request reserved')
   client=genai.Client(api_key=key,http_options=types.HttpOptions(timeout=180000,headers={'X-Server-Timeout':'180'},retry_options=types.HttpRetryOptions(attempts=1),client_args={'event_hooks':{'response':[observer]}}))
  if not (d/'reserved.json').exists():put(d/'reserved.json',dict(count=4,method=method,generation=g))
  put(d/'api_reserved.json',dict(logical_requests=1,slots=4,maximum_HTTP_attempts=2))
  class Captured(transport.old.legacy.common.CapturedClient):
   def generate_content(self,**kw):
    observer.attempt=len(list(d.glob('attempt_*_intent.json')));observer.began=time.perf_counter()
    if observer.attempt>=2:raise ValueError('HTTP_cap_no_send')
    return super().generate_content(**transport.frozen_kwargs(d))
  request=dict(method=method,generation=g,seed=SEED+g,prompt_sha256=sha(d/'prompt.txt'),schema_sha256=sha(d/'schema.json'),image_sha256=sha(root/'context/scene.png'))
  print(json.dumps(dict(event='API_start',method=method,iteration=g,seed=SEED+g,logical_requests=1,maximum_HTTP_attempts=2,model=SETTINGS['model'])),flush=True)
  proxy=Captured(client,d,Journal(d),request)
  generator=transport.adapter.GeminiStructuredGenerator(**SETTINGS,client=proxy,telemetry_enabled=True,sleep_fn=sleep_fn)
  from thesis.llm.image_attachment import ImageAttachment
  try:
   with patch.object(transport.adapter,'TRANSIENT_STATUS_CODES',{503}):generator.generate(prompt=(d/'prompt.txt').read_text(encoding='utf-8'),response_schema=unseal(d/'schema.json'),seed=SEED+g,attachment=ImageAttachment((root/'context/scene.png').read_bytes()))
  except Exception as exc:error=transport.old.engine.v2.safe_error(exc)
  finally:
   if own_client:client.close()
  raw=proxy.last_raw
 if raw:
  finish=[x.get('finish_reason') for x in (raw.get('sdk_response') or {}).get('candidates',[])];ledger=model.ledger(raw.get('text') or json.dumps(raw.get('parsed')),best,finish);outcome='received' if ledger['processable'] else 'invalid_response'
 else:
  ledger=dict(processable=False,received=None,error='infrastructure_error',slots=[dict(index=i,raw=None,error='infrastructure_error',source_present=False) for i in range(4)],extra_entries=[]);outcome='infrastructure_error'
 data=dict(outcome=outcome,error=error,response_sha256=sha(next(d.glob('attempt_*_response.json'))) if raw else None,HTTP_attempts=len(list(d.glob('attempt_*_intent.json'))),raw_received=raw is not None,telemetry=generator.last_generate_telemetry if 'generator' in locals() else None)
 put(d/'api.json',data);put(d/'ledger.json',ledger);return data,ledger

class Observer:
 def __init__(self,d):self.d=Path(d);self.attempt=None;self.began=None
 def __call__(self,response):
  if self.attempt is None:raise ValueError('HTTP_without_intent')
  name=f'http_{self.attempt:03d}_{len(list(self.d.glob(f"http_{self.attempt:03d}_*.json"))):03d}.json';body=response.request.content
  value=dict(status_code=int(response.status_code),request_body_sha256=hashlib.sha256(body).hexdigest(),body_bytes=len(body),matches_offline=hashlib.sha256(body).hexdigest()==sha(self.d/'offline_HTTP_body.json'),wall_to_headers_s=time.perf_counter()-self.began,request_ids={k:response.headers[k] for k in ('x-request-id','x-goog-request-id','request-id') if k in response.headers},credentials_and_URL_omitted=True)
  print(json.dumps(dict(event='HTTP_receipt',method=self.d.parent.name,iteration=int(self.d.name.rsplit('_',1)[1]),attempt=self.attempt,status=value['status_code'],wall_to_headers_s=value['wall_to_headers_s'])),flush=True)
  put(self.d/name,value);Journal(self.d).write('HTTP_receipt',file=name,sha256=sha(self.d/name),status=value['status_code'])

def endpoint_tail(child):
 paths=list(Path(child).glob('0000_*/compact_000.json'))
 if not paths:return dict(audits=[],absent='No native compact; no endpoint counts inferred')
 path=paths[0];p=unseal(path);audits=[]
 for ref in p['fields'].get('joint_target_generation',{}).get('tail',[]):
  obj=read(pilot.store._verify(path,ref))
  for row in obj['rows']:audits.append({k:row.get(k) for k in ('task','robot','stage','IK_trials','FK_checks','FK_rejected','accepted','proposed','duplicates')})
 return dict(scope='Current-session / failed-action audit tails; accepted means FK qualification at this generator, not collision-free motion',audits=audits,absent=None if audits else 'No failed-action target-generation tail; completed history remains in immutable checkpoint')

def extract_physical(output,child,recovered=False):
 value=physical.engine.extract(child);value['endpoint_generation']=endpoint_tail(child)
 if value.get('evaluation_status')=='unresolved':value['category']='geometry_unresolved'
 if value.get('evaluation_status')=='collision':
  witness=value.get('first_measured_collision') or {}
  value['category']='measured_collision' if witness.get('waypoint')=='initial_HOME' and witness.get('depth_m',0)>0 else 'collision_reported_unattributed'
 paths=list(Path(child).glob('0000_*/compact_000.json'))
 if paths:
  path=paths[0];payload=unseal(path);observed=None;task=(value.get('first_stop') or {}).get('task')
  for ref in payload['fields'].get('queries',{}).get('tail',[]):
   for q in read(pilot.store._verify(path,ref))['rows']:
    if q.get('status')=='unresolved' and (task is None or q.get('task')==task):
     observed=dict(task=q.get('task'),phase=q.get('phase'),robot=q.get('robot'),unexpected=q.get('snapshot',{}).get('collisions',{}).get('unexpected',[]),robot_states=(q.get('state') or {}).get('robots'),scope='observed rejected query, not proof of whole-layout impossibility');break
   if observed:break
  value['geometry_unresolved_observation']=observed
  if observed and value.get('evaluation_status')=='unresolved' and not (value.get('first_stop') or {}).get('waypoint'):
   value['first_stop']=dict(value.get('first_stop') or {},task=observed['task'],waypoint=observed['phase'],robot=observed['robot'],source='recorded unresolved query')
 if (output/'physical_receipt.json').exists():value['native_wall_s']=unseal(output/'physical_receipt.json')['wall_s']
 value['recovered_from_durable_output']=recovered
 return value

def physical_once(root,method,g,i,candidate,evaluate=None):
 output=directory(root,method,g,i);child=output/'evaluation';marker=output/'evaluation_started.json'
 if marker.exists():
  if list(child.glob('0000_*/compact_000.json')) or list(child.glob('0000_*/abandoned.json')):return extract_physical(output,child,True)
  return dict(category='infrastructure_error',reason='uncertain_physical_call_not_repeated',complete_cycle_PASS=False,M=None,A=None,J=None)
 if child.exists():return dict(category='infrastructure_error',reason='partial_evaluation_initialization_not_repeated',complete_cycle_PASS=False,M=None,A=None,J=None)
 child.mkdir();(child/'candidates').mkdir();atomic_json(child/'candidates/0000.json',candidate)
 cm=dict(schema=VERSION+':native_single',count=1,planning_seed=7,candidates=[dict(index=0,path='candidates/0000.json',sha256=fp(candidate),file_sha256=sha(child/'candidates/0000.json'))],validator=pilot.validator_contract(),reachability_preflight=physical.common.reach.contract());atomic_json(child/'manifest.json',cm);atomic_json(child/'results.json',dict(rows=[],sha256=fp([])));atomic_json(child/'state.json',dict(next_index=0,consumed=0,active=None,finished=False))
 put(marker,dict(candidate_sha256=fp(candidate),resume=False,trajectory_reference=None,clock_start=0.,candidate_manifest_sha256=sha(child/'manifest.json')))
 def verified(path):
  if Path(path)!=child or fp(read(child/'candidates/0000.json'))!=fp(candidate) or read(child/'manifest.json')!=json.loads(json.dumps(cm)):raise ValueError('physical_input_integrity')
  return cm
 calls=0
 def native(c,cp,resume,journal,stop):
  nonlocal calls
  if calls or resume or cp.exists() or c!=candidate:raise ValueError('one_cold_native_call')
  calls+=1;put(output/'physical_started.json',dict(candidate_sha256=fp(c),resume=False,trajectory_reference=None,clock_start=0.));tick=time.perf_counter()
  original_progress=journal.progress
  def progress(text):
   original_progress(text)
   if str(text).startswith('ACTION ') or ' EDGE ' in str(text) or ' COMMIT ' in str(text) or str(text).startswith('CONTINUOUS 0 '):print(json.dumps(dict(event='native_progress',method=method,iteration=g,slot=i,message=str(text),native_wall_s=time.perf_counter()-tick)),flush=True)
  journal.progress=progress
  try:return (evaluate or physical.engine.native)(c,cp,False,journal,stop)
  finally:journal.progress=original_progress;put(output/'physical_receipt.json',dict(wall_s=time.perf_counter()-tick,calls=1))
 with physical.common.binding(),patch.object(pilot,'verified',verified),patch.object(pilot.model,'objective',physical.engine.score):pilot.run(child,resume=False,evaluate=native,stop=lambda:(Path(root)/'CANCEL').exists())
 return extract_physical(output,child)

def seal_slot(root,method,g,i,encoding,result,started):
 output=directory(root,method,g,i);past=rows(root,method);key=encoding.get('candidate_sha256');genotype=encoding.get('genotype');gkey=encoding.get('genotype_sha256');complete=bool(result.get('complete_cycle_PASS'))
 category=result.get('category',encoding['category'])
 if category=='preflight_admitted_not_evaluated':raise ValueError('admitted_slot_requires_physical_result')
 stop=copy.deepcopy(result.get('first_stop'))
 if stop:stop['waypoint']=stop.get('waypoint') or stop.get('phase') or stop.get('last_attempted_phase')
 row=dict(slot_id=f'{method}/g{g}/s{i}',method=method,generation=g,index=i,genotype=genotype,genotype_sha256=gkey,candidate_sha256=key,selector=dict(layout=encoding['candidate']['layout'],order_id=genotype['order_id']) if encoding.get('candidate') else None,category='complete' if complete else category,evaluation_status=result.get('evaluation_status',category),complete=complete,continuous_replay_PASS=complete,physics_executed=(output/'physical_started.json').exists(),M=result.get('M') if complete else None,A=result.get('A') if complete else None,J=result.get('J') if complete else None,first_stop=stop,completed_action_ids=result.get('completed_action_ids'),first_measured_collision=result.get('first_measured_collision'),collision_scope='measured rejected branch is not layout impossibility',necessary_certificate=encoding.get('desired_preflight') or (encoding.get('decoded') or {}).get('preflight') if category=='reachability_rejected' else None,reason=result.get('reason') or result.get('failure_reasons') or encoding.get('reason'),endpoint_generation=result.get('endpoint_generation'),geometry_unresolved_observation=result.get('geometry_unresolved_observation'),world_target_observation={k:encoding.get(k) for k in ('raw_request','desired_layout','candidate','target_errors','target_match','locality_from_best')},duplicate_of=next((r['slot_id'] for r in past if key and r.get('candidate_sha256')==key),None),genotype_duplicate_of=next((r['slot_id'] for r in past if gkey and r.get('genotype_sha256')==gkey),None),native_wall_s=result.get('native_wall_s',0.),controller_wall_s=time.perf_counter()-started,wall_scope='Current slot-processing span; recovered prior work remains in cumulative invocation wall and durable native receipt',recovered_from_durable_output=result.get('recovered_from_durable_output',False),cross_method_duplicate_of=next((r['slot_id'] for m in METHODS if m!=method for r in rows(root,m) if key and r.get('candidate_sha256')==key),None),artifacts={p.relative_to(output).as_posix():sha(p) for p in output.rglob('*') if p.is_file() and p.name!='summary.json'})
 if complete:
  if any(type(row[k]) not in (int,float) or not math.isfinite(row[k]) for k in ('M','A','J')):raise ValueError('complete_metrics_required')
  if abs(.5*row['M']/pilot.model.M0+.5*row['A']/pilot.model.A0-row['J'])>1e-12:raise ValueError('J_integrity')
 put(output/'summary.json',row);Journal(Path(root)/'journal').write('slot_sealed',method=method,generation=g,index=i,summary_sha256=sha(output/'summary.json'),category=row['category']);atomic_json(Path(root)/'progress.json',status(root));s=status(root)['methods'][method]
 print(json.dumps(dict(method=method,iteration=g,slot=i,category=row['category'],first_stop=stop,wall_s=row['controller_wall_s'],native_wall_s=row['native_wall_s'],complete=s['complete'],best_J=s['best_J'],API_attempts=s['API_attempts'],API_tokens=s['API_tokens'])),flush=True);return row

def review(root):
 root=Path(root);verify(root);s=status(root);checks={}
 for method in METHODS:
  rr=[r for r in rows(root,method) if r['generation']==0];checks[method+'_all_slots_terminal']=len(rr)==BATCHES[method]
  if method in ('base','rcp'):
   d=directory(root,method,0);f=unseal(d/'feedback.json');checks[method+'_initial_without_best']=f['best_cumulative'] is None and not f['observed_selectors']
   ledger=unseal(d/'ledger.json') if (d/'ledger.json').exists() else {};checks[method+'_received_four_JSON']=bool(ledger.get('JSON_received')) and ledger.get('received')==4
   checks[method+'_no_uncertain']=not any(r['category']=='infrastructure_error' for r in rr)
 checks['Base_RCP_fixed_difference_only']=model.strict.strip_rcp((directory(root,'rcp',0)/'prompt.txt').read_text(encoding='utf-8'))==(directory(root,'base',0)/'prompt.txt').read_text(encoding='utf-8')
 checks['no_unknown_operations']=not s['unknown_invocations'] and not s['halt']
 value=dict(version=VERSION,review='PASS' if all(checks.values()) else 'FAIL',checks=checks,scope='Technical integrity/accounting/HTTP JSON four outputs and own-feedback; no feasibility/completion/J threshold',first_iteration_summary_sha256={r['slot_id']:sha(directory(root,r['method'],0,r['index'])/'summary.json') for method in METHODS for r in rows(root,method) if r['generation']==0})
 if not all(value for name,value in checks.items() if name.endswith('_all_slots_terminal')):
  value['review']='PENDING';return value
 if (root/'review.json').exists():
  if unseal(root/'review.json')!=value:raise ValueError('review_is_immutable')
 else:put(root/'review.json',value)
 return value

def resume(root,method,*,through=19,execute=False,client=None,evaluate=None,technical=False,fault=None,sleep_fn=time.sleep):
 began=time.perf_counter();root=Path(root).resolve();m=unseal(root/'manifest.json')
 if method not in METHODS or not execute or not 0<=through<20 or technical!=m['technical_fake_only'] or (not technical and (client is not None or evaluate is not None)):raise ValueError('explicit_method_and_mode_required')
 with api.lock(root),physical.source.previous.prior.previous.frozen.integrity_cache():
  for p in root.rglob('journal_pending.json'):Journal(p.parent).recover()
  verify(root);state=status(root)
  if state['halt']:return state
  if state['unknown_invocations']:put(root/'halt.json',dict(reason='unknown_invocation_wall_or_operation_no_automatic_retry'));return status(root)
  inv=root/'invocations'/str(time.time_ns());inv.mkdir(parents=True);put(inv/'start.json',dict(method=method,started_unix_s=time.time()))
  available=lambda:state['wall_s']+time.perf_counter()-began<m['wall_limit_s'] and not (root/'CANCEL').exists()
  try:
   for g in range(through+1):
    if len([r for r in rows(root,method) if r['generation']==g])==BATCHES[method]:continue
    if g and (not (root/'review.json').exists() or unseal(root/'review.json')['review']!='PASS'):return status(root)
    if not available():return status(root)
    verify_runtime(root,m);c=context(root,method,g);d=directory(root,method,g);best=unseal(d/'feedback.json')['best_cumulative'];ledger=None;apirow=None
    if method in ('base','rcp'):
     apirow,ledger=receive(root,method,g,client,sleep_fn)
     if fault:fault('after_response',method,g,-1)
    elif not (d/'reserved.json').exists():put(d/'reserved.json',dict(count=BATCHES[method],method=method,generation=g))
    for i in range(BATCHES[method]):
     if not available():return status(root)
     output=directory(root,method,g,i);output.mkdir(parents=True,exist_ok=True)
     if (output/'summary.json').exists():continue
     tick=time.perf_counter();print(json.dumps(dict(event='slot_start',method=method,iteration=g,slot=i,planning_seed=7)),flush=True)
     if not (output/'raw.json').exists():
      if method in ('base','rcp'):raw=ledger['slots'][i]['raw'];put(output/'raw.json',ledger['slots'][i])
      else:
       parents=[dict(raw_id=r['slot_id'],generation=r['generation'],genotype=r['genotype'],result=r) for r in rows(root,method) if r['generation']==g-1]
       proposal=ga.propose('ga',SEED,g,i,f'ga/g{g}/s{i}',parents,config=ga.Config(**m['GA_config'])) if method=='ga' else ga.common.propose('random',SEED,g,i,4*g+i,[])
       put(output/'raw.json',proposal)
     raw=unseal(output/'raw.json')
     if not (output/'encoding.json').exists():
      if (output/'encoding_started.json').exists():
       encoded=dict(category='infrastructure_error',admitted=False,reason='uncertain_encoding_not_repeated',candidate=None,genotype=None);put(output/'encoding.json',encoded)
      elif method in ('base','rcp') and not ledger['processable']:
       encoded=dict(category='infrastructure_error' if apirow['outcome']=='infrastructure_error' else 'input_invalid' if raw.get('error') else 'not_processed_batch_rejected',reason=raw.get('error') or ledger.get('error'),admitted=False,raw_request=raw['raw'],genotype=None,candidate=None);put(output/'encoding.json',encoded)
      else:
       put(output/'encoding_started.json',dict(raw_sha256=sha(output/'raw.json')))
       if fault:fault('during_encoding',method,g,i)
       if method in ('base','rcp'):encoded=model.strict.process(raw['raw'],i,method,best)
       else:
        genotype=raw['genotype'];decoded=model.strict.common.decoder.decode(genotype,method,raw['raw_id']);encoded=dict(decoded=decoded,genotype=genotype,genotype_sha256=fp(genotype),candidate=decoded.get('candidate'),candidate_sha256=decoded.get('candidate_sha256'),admitted=decoded['admitted'],category=model.strict.decoded_category(decoded),reason=decoded.get('failure'))
       put(output/'encoding.json',encoded)
       if fault:fault('after_encoding',method,g,i)
     encoded=unseal(output/'encoding.json');result={}
     if encoded['admitted']:
      if not available():return status(root)
      verify_runtime(root,m);result=physical_once(root,method,g,i,encoded['candidate'],evaluate)
      if fault:fault('after_physical',method,g,i)
     row=seal_slot(root,method,g,i,encoded,result,tick)
     if fault:fault('after_seal',method,g,i)
     if row['category']=='infrastructure_error' and (apirow is None or apirow['outcome']!='infrastructure_error'):put(root/'halt.json',dict(reason='native_or_encoding_infrastructure_error',slot=row['slot_id']));return status(root)
    if apirow and apirow['outcome']=='infrastructure_error':
     err=apirow.get('error') or {}
     if not isinstance(err.get('status_code'),int):put(root/'halt.json',dict(reason='uncertain_API_no_resend',method=method,generation=g))
     return status(root)
   return status(root)
  finally:put(inv/'finish.json',dict(wall_s=time.perf_counter()-began));atomic_json(root/'progress.json',status(root))

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','review','resume'));p.add_argument('--root',type=Path,default=DEFAULT);p.add_argument('--method',choices=METHODS);p.add_argument('--through',type=int,default=19);p.add_argument('--execute',action='store_true');a=p.parse_args()
 with physical.source.previous.prior.previous.frozen.integrity_cache():
  if a.mode=='prepare':prepare(a.root);v=status(a.root)
  elif a.mode=='review':v=review(a.root)
  elif a.mode in ('verify','status'):verify(a.root);v=status(a.root)
  else:v=resume(a.root,a.method,through=a.through,execute=a.execute)
 print(json.dumps(v,indent=2))
if __name__=='__main__':main()
