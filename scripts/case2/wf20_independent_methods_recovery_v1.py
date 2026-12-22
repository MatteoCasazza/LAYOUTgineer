"""Conservative independent continuation while RCP g18 remains closed on 503.

The scientific/recovery runners are immutable. compact_resume below differs
from compact v2 resume only in the execution admission predicate (AST tested).
Status, verification, transport, accounting and retention remain the originals.
"""
import argparse, contextlib, json, sys, time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import wf20_overnight_v1 as overnight
import recover_wf20_API_exhaustion_v1 as recovery
campaign=recovery.campaign
s=campaign.s; old=campaign.old; api=campaign.api
identity=campaign.identity; compact_access=campaign.compact_access
verify=campaign.verify; status=campaign.status; policy=campaign.policy
maintain=campaign.maintain; pause_receipt=campaign.pause_receipt
_checkpoint_observations=campaign._checkpoint_observations
VERSION='WF20_independent_methods_recovery_v1'
METHODS=('base','random','ga')
TARGET=Path('rcp/generation_018')
_ORIGINAL_BLOCKED=overnight.blocked


def paused_inventory(root):
 root=Path(root)
 return recovery.prior.inventory([p for p in (root/'rcp').rglob('*') if p.is_file()],root)


def isolated_pause(root,method):
 """Fail closed; inspect ALL batches, not the first status pointer."""
 root=Path(root)
 if method not in METHODS:raise ValueError('independent_method_required')
 pending=[d.parent for d in api.batches(root) if not (d.parent/'api.json').exists() and list(d.glob('session_*'))]
 if pending!=[root/TARGET]:raise ValueError('only_closed_RCP_g18_pause_allowed')
 d=root/TARGET; sessions=sorted((d/'api_sessions').glob('session_*'))
 if [p.name for p in sessions]!=['session_000','session_001']:raise ValueError('RCP_two_sessions_required')
 if any((d/n).exists() for n in ('api.json','reserved.json','ledger.json','attempt_000_response.json')) or list(d.glob('slot_*')):raise ValueError('RCP_must_remain_unconsumed')
 if not (d/'api_reserved.json').exists():raise ValueError('RCP_logical_request_required')
 if s.sealed(d/'api_reserved.json')!=dict(logical_requests=1,slots_on_response=4,maximum_sessions=3,maximum_HTTP_attempts=18):raise ValueError('RCP_original_budget_required')
 from journal_windows_v2 import Journal
 for sd in sessions:
  if not (sd/'finish.json').exists() or s.sealed(sd/'finish.json')['outcome']!='paused_api' or (sd/'journal_pending.json').exists():raise ValueError('RCP_session_not_closed')
  intents=sorted(sd.glob('attempt_*_intent.json')); receipts=sorted(sd.glob('attempt_*_receipt.json'))
  errors=sorted(sd.glob('attempt_*_error.json')); http=sorted(sd.glob('http_*.json'))
  if not 1<=len(intents)<=6 or len(receipts)!=len(intents) or len(errors)!=len(intents) or len(http)!=len(intents) or list(sd.glob('attempt_*_response.json')):raise ValueError('RCP_attempts_not_closed')
  expected=[f'attempt_{i:03d}' for i in range(len(intents))]
  for paths,suffix in ((intents,'_intent.json'),(receipts,'_receipt.json'),(errors,'_error.json')):
   if [p.name for p in paths]!=[n+suffix for n in expected]:raise ValueError('RCP_attempt_sequence')
  _,_,last=Journal._prefix(None,(sd/'progress.jsonl').read_bytes())
  if last!=recovery.prior.data(sd/'status.json')['last_progress']:raise ValueError('RCP_journal_chain')
  for p in receipts:
   r=s.sealed(p)
   if r['status_code']!=503 or (r.get('error') or {}).get('status_code')!=503:raise ValueError('RCP_confirmed503_required')
   prefix=p.name.removesuffix('_receipt.json')
   if set(r['artifacts'])!={prefix+x for x in ('_intent.json','_payload.json','_error.json')}:raise ValueError('RCP_receipt_evidence_required')
   for n,h in r['artifacts'].items():
    if s.sha(sd/n)!=h:raise ValueError('RCP_attempt_artifact_changed')
  if any(recovery.prior.data(p).get('error',{}).get('status_code')!=503 for p in errors):raise ValueError('RCP_non503_error')
  if any(s.sealed(p)['status_code']!=503 or s.sealed(p)['request_body_sha256']!=s.sha(d/'offline_HTTP_body.json') for p in http):raise ValueError('RCP_HTTP_evidence')
 return dict(method='rcp',generation=18,state='paused_api',sessions=2,maximum_sessions=3,pending_unconsumed_slots=4)


def execution_block(root,method):
 isolated_pause(root,method)
 return None # Sole admission exception; original API status/verifier remain active.


def blocked(driver,state):
 try:pause=isolated_pause(driver.root,driver.method)
 except (ValueError,KeyError,OSError):return 'API_state'
 if not state.get('API_state') or any(state['API_state'].get(k)!=v for k,v in pause.items()):return 'API_state'
 if state['API_state'].get('requires_explicit_decision'):return 'API_state'
 # All global guards stay mandatory. Only the audited closed foreign pause is local.
 return _ORIGINAL_BLOCKED(driver,dict(state,API_state=None))


def resume(root,method,*,through=19,execute=False,technical=False,**kwargs):
 root=Path(root).resolve()
 if not execute or method not in METHODS or not 0<=through<20:raise ValueError('explicit_independent_execution_required')
 # Recovery verification hashes the imported execution.lock; on Windows it
 # must run outside that byte-range lock, as in the original recovery driver.
 m=recovery.verify(root)
 with old.api.lock(root):
  if technical!=m['technical_fake_only'] or (not technical and any(kwargs.get(k) is not None for k in ('client','evaluate'))):raise ValueError('original_execution_mode_required')
  driver=Driver(root,method); state=recovery.status(root)
  if blocked(driver,state):return state
  isolated_pause(root,method)
  rows=driver.rows()
  nextg=overnight.generation(rows[method],19) # Reject partial/duplicate generations.
  if nextg is None or nextg>through:return state
  if any(not driver.retained(m,g) for m in overnight.METHODS for g in {row['generation'] for row in rows[m]}):raise ValueError('compact_retention_not_closed')
  frozen=paused_inventory(root)
  before={p.relative_to(root).as_posix():s.sha(p) for p in root.glob('*/generation_*/slot_*/summary.json')}
  old.Journal(root/'journal').write('independent_method_continuation_admitted',version=VERSION,method=method,generation=nextg,driver_sha256=s.sha(Path(__file__)),paused_RCP_inventory_sha256=s.digest(frozen),sealed_before=state['sealed'],charged_wall_s_before=state['wall_s'],planned=320,wall_limit_s=432000)
  try:
   with recovery.scope(),recovery.prior.execution(root),patch.object(old.api,'lock',lambda p:contextlib.nullcontext()):
    compact_resume(root,method,through=through,execute=True,technical=technical,**kwargs)
  finally:
   if frozen!=paused_inventory(root):raise ValueError('paused_RCP_history_changed')
   if any(s.sha(root/n)!=h for n,h in before.items()):raise ValueError('sealed_history_changed')
 recovery.verify(root)
 return recovery.status(root)


class Driver(overnight.Driver):
 def __init__(self,root,method):
  super().__init__(root); self.method=method
 def resume(self,method,g):
  if method!=self.method:raise ValueError('selected_method_changed')
  return resume(self.root,method,through=g,execute=True)


def compact_resume(root,method,*,through=0,execute=False,technical=False,free=None,fault=None,**kwargs):
 root=Path(root).resolve()
 if not execute or method not in old.METHODS or not 0<=through<20:raise ValueError('explicit_execution_required')
 with old.api.lock(root):
  m=verify(root);pause=root/'storage_pause.json'
  blocked=execution_block(root,method)
  if blocked and (blocked['method']!=method or blocked['requires_explicit_decision']):return status(root)
  if any(not p.with_name('finish.json').exists() for p in root.glob('invocations/*/start.json')):
   if not pause.exists():pause_receipt(root,dict(reason='unknown_invocation_requires_review',automatic_resume_allowed=False))
   return status(root)
  if pause.exists() and not s.sealed(pause)['automatic_resume_allowed']:return status(root)
  # A physical call without a sealed slot can never be automatically repeated.
  if any(not p.with_name('summary.json').exists() for p in root.glob('*/generation_*/slot_*/evaluation_started.json')):
   if not pause.exists():pause_receipt(root,dict(reason='unsealed_evaluation_requires_review',automatic_resume_allowed=False,checkpoint_observations=_checkpoint_observations(root)))
   return status(root)
  guard=s.Guard(root,policy(root),free=free);nextg=next((g for g in range(20) if sum(r['generation']==g for r in old.rows(root,method))<4),20)
  maintenance_only=nextg>through
  phase={'name':'pre_entry'};original_receive=api.receive;original_physical=old.physical_once;original_atomic=old.pilot.store._atomic;original_put=old.pilot.store._put
  original_capture=old.transport.old.legacy.common.CapturedClient.generate_content
  def receive(*a,**kw):
   phase['name']='before_API';guard.phase='before_API';guard.check('API');phase['name']='API';return original_receive(*a,clock=clock,api_fault=api_fault,**kw)
  def capture(self,**kw):
   guard.phase='API_dispatch';guard.check('API');return original_capture(self,**kw)
  def physical(*a,**kw):
   phase['name']='before_evaluation';guard.phase='before_evaluation';guard.check('evaluation');phase['name']='inflight_evaluation';guard.phase='inflight_evaluation'
   try:return original_physical(*a,**kw)
   finally:
    if not isinstance(sys.exc_info()[1],s.StoragePause):phase['name']='after_evaluation'
  def atomic(path,data,*a,**kw):guard.check('volumetric_write',len(data));return original_atomic(path,data,*a,**kw)
  def blob(path,value):guard.check('volumetric_write',len(old.pilot.store._encode(value)));return original_put(path,value)
  clock=kwargs.pop('clock',time.perf_counter);api_fault=kwargs.pop('api_fault',None)
  started=time.perf_counter();maintenance_wall=0.
  def maintenance():
   nonlocal maintenance_wall
   tick=time.perf_counter()
   try:return maintain(root,fault=fault,guard=guard)
   finally:maintenance_wall+=time.perf_counter()-tick
  try:
   phase['name']='maintenance';guard.phase='maintenance'
   maintenance() # Finish any committed partial transaction BEFORE new work.
   if maintenance_only:return status(root)
   phase['name']='pre_entry';guard.phase='pre_entry';guard.check('batch')
   if pause.exists():
    # Only our own previously verified pre-entry pause is superseded, never scientific data.
    archive=root/'storage_pauses'/str(time.time_ns());s.publish(archive,s.sealed(pause));pause.unlink()
   with identity(),compact_access(root),api.scope(clock=clock,api_fault=api_fault),patch.multiple(old,receive=receive,physical_once=physical),patch.object(old.api,'lock',lambda p:contextlib.nullcontext()),patch.multiple(old.pilot.store,_atomic=atomic,_put=blob),patch.object(old.transport.old.legacy.common.CapturedClient,'generate_content',capture):
    # We already hold the single writer lock. Existing API session semantics are reused.
    old.resume(root,method,through=nextg,execute=True,technical=technical,**kwargs)
   phase['name']='maintenance';guard.phase='maintenance'
   maintenance()
  except api.PausedAPI:pass
  except s.StoragePause as exc:
   # In-session API and in-flight evaluation pauses are deliberately not auto-resumed.
   automatic=phase['name'] in ('pre_entry','before_API','before_evaluation','maintenance')
   pause_receipt(root,dict(reason='paused_storage',automatic_resume_allowed=automatic,phase=phase['name'],check=exc.receipt,checkpoint_observations=_checkpoint_observations(root) if not automatic else [],physical_resume_supported=False))
  finally:
   out=root/'storage_monitor'/str(time.time_ns());s.publish(out,dict(method=method,requested_through=through,executed_through=nextg,checks=guard.checks,maintenance_wall_s=maintenance_wall,wrapper_wall_s=time.perf_counter()-started))
  return status(root)


def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('mode',choices=('check','run')); p.add_argument('--root',required=True,type=Path)
 p.add_argument('--method',required=True,choices=METHODS); p.add_argument('--through',type=int,choices=range(20),default=19)
 p.add_argument('--max-hours',type=float,default=10); p.add_argument('--logs',type=Path,default=ROOT/'logs/case2/wf20_independent_v1')
 p.add_argument('--execute',action='store_true'); a=p.parse_args(); d=Driver(a.root.resolve(),a.method)
 if a.mode=='check':
  with d.cache():d.verify(); state=d.status()
  reason=blocked(d,state)
  print(json.dumps(dict(version=VERSION,verification='PASS',stop_reason=reason,next_generation=overnight.generation(d.rows()[a.method],a.through),campaign=overnight.compact_state(state),isolated_pause=isolated_pause(d.root,a.method) if reason is None else None),indent=2));return
 if not a.execute:p.error('--execute required; no work started')
 base_put=overnight.put
 def put(path,value):
  if Path(path).name=='plan.json':
   value=dict(value,recovery_driver_sha256=s.sha(Path(__file__)),paused_RCP_inventory=paused_inventory(d.root),admission='Only RCP g18, exactly two closed confirmed503 sessions; original global API status remains visible. No RCP resume.',protocol_deviation='Versioned administrative exception to original global API pause. Original scientific manifest unchanged.')
  return base_put(path,value)
 with patch.object(overnight,'blocked',blocked),patch.object(overnight,'VERSION',VERSION),patch.object(overnight,'put',put):
  result=overnight.run(a.root,a.method,a.through,a.logs,max_hours=a.max_hours,driver=d)
 raise SystemExit(result['exit_code'])

if __name__=='__main__':main()
