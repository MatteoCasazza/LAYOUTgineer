"""Opt-in 20x4 API sessions v1: confirmed503 pauses do not consume proposals."""
import argparse,copy,functools,json,os,sys,time,hashlib
from pathlib import Path
from contextlib import contextmanager,nullcontext
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_campaign_20x4_review_v1 as previous
old=previous.old;model=previous.model
VERSION='case2_normalized_20x4_API_sessions_v1';DEFAULT=ROOT/'results/case2/wf20';SEED=1707
BACKOFF=(15,30,60,120,180);SESSION_LIMIT=900;MAX_SESSIONS=3
_BASE_PUT=old.put;_BASE_STATUS=old.status;_BASE_VERIFY=old.verify;_BASE_HASHCODE=old.hashcode
sha,read,unseal,fp=old.sha,old.read,old.unseal,old.fp
class PausedAPI(Exception):pass

def put(path,value):
 # The reused loop also closes uncertain sends; preserve the first distinct halt.
 if Path(path).name=='halt.json' and Path(path).exists():
  before=unseal(path)
  if value.get('reason')=='uncertain_API_no_resend' and all(before.get(k)==value.get(k) for k in ('method','generation')) and before['reason'] in ('uncertain_API_no_resend','schema_error_no_retry','client_setup_error_no_send'):return
 return _BASE_PUT(path,value)

def batches(root):return sorted(Path(root).glob('*/generation_*/api_sessions'))
def blocked_batch(root):
 for sessions in batches(root):
  d=sessions.parent
  if (d/'api.json').exists():continue
  if list(sessions.glob('session_*')):
   response=bool(list(sessions.glob('session_*/attempt_*_response.json')))
   return dict(method=d.parent.name,generation=int(d.name.rsplit('_',1)[1]),state='response_received_pending_processing' if response else 'paused_api',sessions=len(list(sessions.glob('session_*'))),maximum_sessions=3,requires_explicit_decision=len(list(sessions.glob('session_*')))>=3 and not response,pending_unconsumed_slots=4)
 return None

def hashcode():
 h=_BASE_HASHCODE()
 for p in (Path(__file__),Path(previous.__file__)):h[str(p.resolve())]=sha(p)
 return h

@contextmanager
def scope(*,clock=time.perf_counter,api_fault=None):
 with patch.object(previous,'VERSION',VERSION),patch.multiple(old,model=model,VERSION=VERSION,SEED=SEED,DEFAULT=DEFAULT,PROTECTED=old.PROTECTED+('wc10','wn2s1','wn10'),hashcode=hashcode,put=put,status=status_inner,verify=verify_inner,receive=functools.partial(receive,clock=clock,api_fault=api_fault),review=previous.review_inner):yield

def prepare(root,technical=False,*,ga_config=None):
 root=Path(root).resolve();evidence=previous.readiness();base_put=old.put
 history={str(p.relative_to(ROOT/'results/case2/wn10')):sha(p) for p in (ROOT/'results/case2/wn10').rglob('*') if p.is_file()}
 def put(path,value):
  if Path(path)==root/'manifest.json':
   base_put(root/'readiness.json',evidence);base_put(root/'WN10_inventory.json',history)
   value=copy.deepcopy(value);value['active_transport']='confirmed503_sessions_v1';value['artifact_sha256'].update({n:sha(root/n) for n in ('readiness.json','WN10_inventory.json')})
   value.update(API_sessions=dict(version='confirmed503_sessions_v1',maximum_sessions_per_batch=3,maximum_sends_per_session=6,backoff_seconds=list(BACKOFF),cooperative_session_wall_s=900,HTTP_timeout_s=180,server_timeout_s=180,SDK_attempts=1),maximum_logical_API_requests=40,maximum_API_sessions=120,maximum_HTTP_attempts=720,retry='Only confirmed503, same frozen payload:15/30/60/120/180s. Up to6 sends/session,3sessions/batch. Session900s cooperative; in-flight request may exceed. Persistent503 leaves4 pending/unconsumed and blocks all methods. Resume explicitly opens next session; after3 requires explicit decision.',error_accounting='503-only pause:zero consumed slots. HTTP400/504/schema/uncertain send:stop distinctly; seal4 infrastructure-error slots, no automatic resend. JSON/selector invalid after received response:consume4, never regenerate.',first_iteration_review='Integrity, selector validity and physical entries separated;16 terminal and no infrastructure/uncertainty required. No feasibility threshold.',history_imported=False,source_smoke='Readiness only; no WN10 candidates/incumbents/results imported')
  return base_put(path,value)
 with scope(),patch.object(old,'GA_CONFIG',ga_config or old.ga.Config()),patch.object(old,'put',put):return old.prepare(root,technical=technical)

def status_inner(root):
 root=Path(root);s=_BASE_STATUS(root);paused=blocked_batch(root)
 for method,v in s['methods'].items():
  sessions=list((root/method).glob('generation_*/api_sessions/session_*'))
  responses=[p for d in sessions for p in d.glob('attempt_*_response.json')];errors=[p for d in sessions for p in d.glob('attempt_*_error.json')]
  v.update(API_sessions=len(sessions),API_attempts=sum(len(list(d.glob('attempt_*_intent.json'))) for d in sessions),API_responses=len(responses),API_wall_s=sum(read(p).get('wall_s',0) for p in responses+errors),SDK_request_wall_s=sum(read(p).get('wall_s',0) for p in responses+errors),API_session_wall_s=sum(unseal(d/'finish.json')['wall_s'] for d in sessions if (d/'finish.json').exists()),API_backoff_s=sum(unseal(p)['elapsed_s'] for d in sessions for p in d.glob('backoff_*_finish.json')),API_tokens={})
  v['API_wall_s']=sum(unseal(p)['wall_s'] for d in sessions for p in d.glob('attempt_*_receipt.json'))
  for p in responses:
   for k,x in (read(p).get('sdk_response',{}).get('usage_metadata') or {}).items():
    if type(x) in (int,float):v['API_tokens'][k]=v['API_tokens'].get(k,0)+x
  v['pending_unconsumed_API_slots']=4 if paused and paused['method']==method else 0
  v['pending']=v['consumed']-v['sealed']+v['pending_unconsumed_API_slots']
 s['API_state']=paused;s['pending_unconsumed_API_slots']=4 if paused else 0
 return s

def status(root):
 with scope():return status_inner(root)

def verify_inner(root):
 root=Path(root);m=_BASE_VERIFY(root)
 for sessions in batches(root):
  d=sessions.parent;ss=sorted(sessions.glob('session_*'))
  if len(ss)>3:raise ValueError('API_session_cap')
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

def verify(root):
 if unseal(Path(root)/'readiness.json')!=previous.readiness():raise ValueError('source_readiness_changed')
 with scope():return verify_inner(root)

def finish_session(sd,outcome,tick,clock,*,recovered=False):
 if not (sd/'finish.json').exists():
  wall=sum(read(p).get('wall_s',0) for p in list(sd.glob('attempt_*_response.json'))+list(sd.glob('attempt_*_error.json')))+sum(unseal(p)['elapsed_s'] for p in sd.glob('backoff_*_finish.json')) if recovered else clock()-tick
  old.put(sd/'finish.json',dict(outcome=outcome,wall_s=wall,wall_exact=not recovered,recovered_from_durable_response=recovered))

def complete_batch(root,method,g,raw_path=None,error=None):
 d=old.directory(root,method,g)
 if raw_path:
  target=d/'attempt_000_response.json'
  if not target.exists():target.write_bytes(raw_path.read_bytes())
  raw=read(raw_path);finish=[x.get('finish_reason') for x in raw['sdk_response'].get('candidates',[])];ledger=model.ledger(raw.get('text') or json.dumps(raw.get('parsed')),unseal(d/'feedback.json')['best_cumulative'],finish);outcome='received' if ledger['processable'] else 'invalid_response'
 else:ledger=dict(processable=False,received=None,error='infrastructure_error',slots=[dict(index=i,raw=None,error='infrastructure_error',source_present=False) for i in range(4)],extra_entries=[]);outcome='infrastructure_error'
 if not (d/'reserved.json').exists():old.put(d/'reserved.json',dict(count=4,method=method,generation=g))
 data=dict(outcome=outcome,error=error,response_sha256=sha(raw_path) if raw_path else None,raw_received=raw_path is not None,HTTP_attempts=sum(len(list(sd.glob('attempt_*_intent.json'))) for sd in (d/'api_sessions').glob('session_*')))
 if not (d/'ledger.json').exists():old.put(d/'ledger.json',ledger)
 if not (d/'api.json').exists():old.put(d/'api.json',data)
 return data,ledger

class Observer:
 def __init__(self,sd,d,clock):self.sd,self.d,self.clock=sd,d,clock;self.attempt=None;self.began=None
 def __call__(self,response):
  value=dict(status_code=int(response.status_code),request_body_sha256=hashlib.sha256(response.request.content).hexdigest(),wall_to_headers_s=self.clock()-self.began,request_ids={k:response.headers[k] for k in ('x-request-id','x-goog-request-id','request-id') if k in response.headers},credentials_omitted=True)
  name=f'http_{self.attempt:03d}_{len(list(self.sd.glob("http_*.json"))):03d}.json';old.put(self.sd/name,value);old.Journal(self.sd).write('HTTP_receipt',file=name,sha256=sha(self.sd/name),status=value['status_code'])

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
 if len(ss)>=3:raise PausedAPI('three_API_sessions_exhausted_explicit_decision_required')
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
  finish_session(sd,'paused_api',tick,clock);pause=d/'pauses';pause.mkdir(exist_ok=True);old.put(pause/f'session_{len(ss):03d}.json',dict(state='paused_api',sessions=len(ss)+1,pending_unconsumed_slots=4,requires_explicit_decision=len(ss)+1>=3));old.Journal(root/'journal').write('paused_api',method=method,generation=g,sessions=len(ss)+1,pending_unconsumed_slots=4)
  raise PausedAPI('confirmed503_or_session_time_limit')
 finally:
  if owned:client.close()

def resume(root,method,*,clock=time.perf_counter,api_fault=None,**kw):
 with old.api.lock(Path(root)):
  verify(root);pause=blocked_batch(root)
  if pause and (pause['method']!=method or pause['requires_explicit_decision']):return status(root)
  with scope(clock=clock,api_fault=api_fault),patch.object(old.api,'lock',lambda path:nullcontext()):
   try:old.resume(root,method,**kw)
   except PausedAPI:pass
   return status_inner(root)

def review(root):
 verify(root)
 with scope():return previous.review_inner(root)

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','review','resume'));p.add_argument('--root',type=Path,default=DEFAULT);p.add_argument('--method',choices=old.METHODS);p.add_argument('--through',type=int,default=19);p.add_argument('--execute',action='store_true');p.add_argument('--ga-config',type=Path);a=p.parse_args()
 with old.physical.source.previous.prior.previous.frozen.integrity_cache():
  if a.mode=='prepare':prepare(a.root,ga_config=old.ga.Config(**read(a.ga_config)) if a.ga_config else None);v=status(a.root)
  elif a.mode=='review':v=review(a.root)
  elif a.mode in ('status','verify'):verify(a.root);v=status(a.root)
  else:v=resume(a.root,a.method,through=a.through,execute=a.execute)
 print(json.dumps(v,indent=2))
if __name__=='__main__':main()
