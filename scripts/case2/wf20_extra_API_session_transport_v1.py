"""Opt-in bounded transport: ONLY Base g2 may have one fourth API session.

Functions below retain the frozen WF20 transport logic. The only transport
changes are session_limit(d) at the three original hardcoded cap checks.
Scientific request construction, parser and error rules are unchanged.
"""
import time,json,os,hashlib
from pathlib import Path
import world_campaign_20x4_v1 as base
old,model=base.old,base.model
sha,read,unseal=base.sha,base.read,base.unseal
_BASE_VERIFY=base._BASE_VERIFY
BACKOFF=base.BACKOFF;SEED=base.SEED;PausedAPI=base.PausedAPI
finish_session=base.finish_session;complete_batch=base.complete_batch
Observer=base.Observer;_BASE_STATUS=base._BASE_STATUS
batches=base.batches


def session_limit(d):
 return 4 if Path(d).parts[-2:]==('base','generation_002') else 3

def blocked_batch(root):
 for sessions in batches(root):
  d=sessions.parent
  if (d/'api.json').exists():continue
  if list(sessions.glob('session_*')):
   response=bool(list(sessions.glob('session_*/attempt_*_response.json')))
   return dict(method=d.parent.name,generation=int(d.name.rsplit('_',1)[1]),state='response_received_pending_processing' if response else 'paused_api',sessions=len(list(sessions.glob('session_*'))),maximum_sessions=session_limit(d),requires_explicit_decision=len(list(sessions.glob('session_*')))>=session_limit(d) and not response,pending_unconsumed_slots=4)
 return None

def verify_inner(root):
 root=Path(root);m=_BASE_VERIFY(root)
 for sessions in batches(root):
  d=sessions.parent;ss=sorted(sessions.glob('session_*'))
  if len(ss)>session_limit(d):raise ValueError('API_session_cap')
  for sd in ss:
   start=unseal(sd/'start.json');ii=sorted(sd.glob('attempt_*_intent.json'))
   if start['payload_sha256']!=sha(d/'SDK_request.json'):raise ValueError('session_context_changed')
   if len(ii)>6:raise ValueError('API_session_send_cap')
   for p in ii:
    payload=p.with_name(p.name.replace('_intent.json','_payload.json'))
    if sha(payload)!=read(p)['request']['SDK_payload_sha256'] or sha(payload)!=sha(d/'SDK_request.json'):raise ValueError('session_payload_changed')
   for p in sd.glob('http_*.json'):
    h=unseal(p)
    if h['request_body_sha256']!=sha(d/'offline_HTTP_body.json'):raise ValueError('HTTP_body_changed')
   for event in (sd/'progress.jsonl').read_text().splitlines() if (sd/'progress.jsonl').exists() else []:
    e=json.loads(event)
    if e['kind']=='attempt_closed' and sha(sd/f"attempt_{e['attempt']:03d}_receipt.json")!=e['receipt_sha256']:raise ValueError('attempt_journal_binding')
    if e['kind']=='api_response_saved' and sha(sd/f"attempt_{e['attempt']:03d}_response.json")!=e['response_sha256']:raise ValueError('response_journal_binding')
    if e['kind']=='HTTP_receipt' and sha(sd/e['file'])!=e['sha256']:raise ValueError('HTTP_journal_binding')
   for p in sd.glob('attempt_*_receipt.json'):
    r=unseal(p)
    for name,h in r['artifacts'].items():
     if sha(sd/name)!=h:raise ValueError('attempt_receipt_binding')
  raw=[p for sd in ss for p in sd.glob('attempt_*_response.json')]
  if len(raw)>1:raise ValueError('duplicate_response')
  if (d/'api.json').exists():
   a=unseal(d/'api.json')
   if a['raw_received']:
    if len(raw)!=1 or sha(raw[0])!=a['response_sha256']:raise ValueError('response_session_binding')
    v=read(raw[0]);finish=[x.get('finish_reason') for x in v['sdk_response'].get('candidates',[])]
    if unseal(d/'ledger.json')!=model.ledger(v.get('text') or json.dumps(v.get('parsed')),unseal(d/'feedback.json')['best_cumulative'],finish):raise ValueError('raw_parser_binding')
  elif any((sd/'finish.json').exists() and unseal(sd/'finish.json')['outcome']=='paused_api' for sd in ss):
   if (d/'reserved.json').exists() or list(d.glob('slot_*/summary.json')):raise ValueError('503_pause_consumed_slots')
 return m

def receive(root,method,g,client=None,sleep_fn=time.sleep,*,clock=time.perf_counter,api_fault=None):
 root=Path(root);d=old.directory(root,method,g)
 if (d/'api.json').exists():return unseal(d/'api.json'),unseal(d/'ledger.json')
 sessions=d/'api_sessions';sessions.mkdir(exist_ok=True);ss=sorted(sessions.glob('session_*'))
 # Durable success wins over any interrupted parser/session close. Never resend it.
 raws=[p for sd in ss for p in sd.glob('attempt_*_response.json')]
 if raws:
  if len(raws)!=1:raise ValueError('multiple_responses')
  finish_session(raws[0].parent,'response_received',0,clock,recovered=True)
  return complete_batch(root,method,g,raws[0])
 for sd in ss:
  if (sd/'finish.json').exists() and unseal(sd/'finish.json')['outcome'] not in ('paused_api','response_received'):
   errors=sorted(sd.glob('attempt_*_error.json'));error=read(errors[-1])['error'] if errors else dict(type='UncertainOrInterruptedOperation',status_code=None)
   if not (root/'halt.json').exists():old.put(root/'halt.json',dict(reason=unseal(sd/'finish.json')['outcome'],method=method,generation=g,error=error))
   return complete_batch(root,method,g,error=error)
  if not (sd/'finish.json').exists():
   intents=list(sd.glob('attempt_*_intent.json'));errors=list(sd.glob('attempt_*_error.json'))
   if not intents or len(errors)!=len(intents) or any(read(p)['error'].get('status_code')!=503 for p in errors):
    reason=read(sorted(errors)[-1])['error'] if errors else dict(type='UncertainOrInterruptedOperation',status_code=None,message='No durable confirmed503 or response; no automatic resend')
    code=reason.get('status_code');label='HTTP400_no_retry' if code==400 else 'HTTP504_no_retry' if code==504 else 'uncertain_API_no_resend'
    if not (root/'halt.json').exists():old.put(root/'halt.json',dict(reason=label,method=method,generation=g))
    finish_session(sd,label,0,clock,recovered=True);return complete_batch(root,method,g,error=reason)
   finish_session(sd,'paused_api',0,clock,recovered=True)
 if len(ss)>=session_limit(d):raise PausedAPI('authorized_API_sessions_exhausted_explicit_decision_required')
 if client is None and not os.getenv('GEMINI_API'):raise RuntimeError('GEMINI_API unavailable; no session opened')
 sd=sessions/f'session_{len(ss):03d}';sd.mkdir();tick=clock();old.put(sd/'start.json',dict(method=method,generation=g,session=len(ss),started_unix_s=time.time(),cooperative_wall_s=900,maximum_sends=6,payload_sha256=sha(d/'SDK_request.json')))
 if not (d/'api_reserved.json').exists():old.put(d/'api_reserved.json',dict(logical_requests=1,slots_on_response=4,maximum_sessions=3,maximum_HTTP_attempts=18))
 def available():
  active=sum(max(0,time.time()-unseal(p)['started_unix_s']) for p in root.glob('invocations/*/start.json') if not p.with_name('finish.json').exists())
  return clock()-tick<900 and _BASE_STATUS(root)['wall_s']+active<unseal(root/'manifest.json')['wall_limit_s'] and not (root/'CANCEL').exists()
 observer=Observer(sd,d,clock);owned=client is None
 if owned:
  from google import genai
  from google.genai import types
  try:client=genai.Client(api_key=os.getenv('GEMINI_API'),http_options=types.HttpOptions(timeout=180000,headers={'X-Server-Timeout':'180'},retry_options=types.HttpRetryOptions(attempts=1),client_args={'event_hooks':{'response':[observer]}}))
  except Exception as exc:
   error=old.transport.old.engine.v2.safe_error(exc);label='schema_error_no_retry' if error['type']=='ValidationError' else 'client_setup_error_no_send'
   old.put(sd/'setup_error.json',error);finish_session(sd,label,tick,clock);old.put(root/'halt.json',dict(reason=label,method=method,generation=g,error=error));return complete_batch(root,method,g,error=error)
 request=dict(method=method,generation=g,seed=SEED+g,prompt_sha256=sha(d/'prompt.txt'),schema_sha256=sha(d/'schema.json'),image_sha256=sha(root/'context/scene.png'))
 proxy=old.transport.old.legacy.common.CapturedClient(client,sd,old.Journal(sd),request)
 try:
  for i in range(6):
   if i:
    wait=BACKOFF[i-1];old.put(sd/f'backoff_{i:03d}_start.json',dict(requested_s=wait));began=clock();remaining=wait
    while remaining>0 and available():
     part=min(30,remaining,max(0,900-(clock()-tick)));sleep_fn(part);remaining-=part
    old.put(sd/f'backoff_{i:03d}_finish.json',dict(requested_s=wait,elapsed_s=clock()-began,completed=remaining<=0))
   if not available():break
   observer.attempt=i;observer.began=clock();error=None
   print(json.dumps(dict(event='API_attempt',method=method,iteration=g,session=len(ss),attempt=i,elapsed_session_s=clock()-tick)),flush=True)
   try:proxy.generate_content(**old.transport.frozen_kwargs(d))
   except Exception as exc:error=old.transport.old.engine.v2.safe_error(exc)
   prefix=f'attempt_{i:03d}';names=[p for p in sd.glob(prefix+'_*') if p.name.endswith(('_intent.json','_payload.json','_error.json','_response.json'))]
   code=200 if proxy.last_raw is not None else (error or {}).get('status_code')
   old.put(sd/(prefix+'_receipt.json'),dict(status_code=code,wall_s=clock()-observer.began,backoff_before_s=0 if not i else BACKOFF[i-1],artifacts={p.name:sha(p) for p in names},error=error))
   old.Journal(sd).write('attempt_closed',attempt=i,status=code,receipt_sha256=sha(sd/(prefix+'_receipt.json')))
   print(json.dumps(dict(event='API_result',method=method,iteration=g,session=len(ss),attempt=i,status=code,wall_s=clock()-observer.began)),flush=True)
   if proxy.last_raw is not None:
    if api_fault:api_fault('after_raw_response')
    finish_session(sd,'response_received',tick,clock);return complete_batch(root,method,g,sd/(prefix+'_response.json'))
   if code!=503:
    reason='HTTP400_no_retry' if code==400 else 'HTTP504_no_retry' if code==504 else 'schema_error_no_retry' if (error or {}).get('type')=='ValidationError' else 'uncertain_API_no_resend' if code is None else 'HTTP_other_no_retry'
    finish_session(sd,reason,tick,clock);old.put(root/'halt.json',dict(reason=reason,method=method,generation=g,error=error));return complete_batch(root,method,g,error=error)
  finish_session(sd,'paused_api',tick,clock);pause=d/'pauses';pause.mkdir(exist_ok=True);old.put(pause/f'session_{len(ss):03d}.json',dict(state='paused_api',sessions=len(ss)+1,pending_unconsumed_slots=4,requires_explicit_decision=len(ss)+1>=session_limit(d)));old.Journal(root/'journal').write('paused_api',method=method,generation=g,sessions=len(ss)+1,pending_unconsumed_slots=4)
  raise PausedAPI('confirmed503_or_session_time_limit')
 finally:
  if owned:client.close()
