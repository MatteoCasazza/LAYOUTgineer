"""WF20 Compact Projection v2. New roots only; no physical mid-candidate resume."""
import argparse,contextlib,dataclasses,json,os,sys,time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_campaign_20x4_GA_selection_v2 as previous
from thesis.experiments import wf20_compact_schema_v2 as s
from thesis.experiments import wf20_compact_retention_v2 as retention
from thesis.experiments.wf20_compact_verify_v2 import verify_pack
from thesis.experiments import wf20_compact_projection_v2 as projection
from thesis.experiments import wf20_compact_schema_v1 as helpers
from thesis.experiments import wf20_compact_verify_v1 as common_verify
old=previous.old;api=previous.previous;VERSION=s.RUN_VERSION
_ORIGINAL_HASH=previous.hashcode

def hashcode():
 h=_ORIGINAL_HASH()
 for p in (Path(__file__),Path(s.__file__),Path(retention.__file__),Path(projection.__file__),Path(helpers.__file__),Path(common_verify.__file__),ROOT/'src/thesis/experiments/wf20_compact_verify_v2.py'):h[str(p.resolve())]=s.sha(p)
 return h

@contextlib.contextmanager
def identity():
 with previous.scope(),patch.multiple(api,VERSION=VERSION,hashcode=hashcode):yield

def policy(root):
 d=s.sealed(Path(root)/'manifest.json')['storage']['policy'];return s.Policy(**d)

def prepare(root,*,technical=False,storage_policy=None,enable_pruning=False):
 cfg=storage_policy or s.Policy();base_put=old.put
 def put(path,v):
  if Path(path)==Path(root).resolve()/'manifest.json':
   v=dict(v,storage=dict(version=s.VERSION,policy=dataclasses.asdict(cfg),pruning_enabled=bool(enable_pruning),mode='compact_local',loss=s.LOSS,retention_boundary='after invocation closes, at most one generation per command',physical_mid_evaluation_resume=False))
  return base_put(path,v)
 with identity(),patch.object(old,'put',put):return api.prepare(root,technical=technical,ga_config=previous.ga.Config(selection='uniform_random'))

@contextlib.contextmanager
def compact_access(root):
 missing,proofs=retention.claims(root);base_sha=old.sha;base_proof=old.proof
 def sha(p):
  p=Path(p)
  if not p.exists() and str(p.resolve()) in missing:return missing[str(p.resolve())] # archived claim, NOT a file read
  return base_sha(p)
 def proof(path,row):return proofs[row['slot_id']] if row['slot_id'] in proofs else base_proof(path,row)
 with patch.multiple(old,sha=sha,proof=proof):yield

def verify(root):
 with identity(),compact_access(root):
  m=api.verify(root)
  if m['GA_config']['selection']!='uniform_random' or m['storage']['version']!=s.VERSION:raise ValueError('compact_protocol_configuration')
  return m

def status(root):
 with identity(),compact_access(root):v=api.status(root)
 p=Path(root)/'storage_pause.json';v['storage_pause']=s.sealed(p) if p.exists() else None
 v['storage_mode']='compact_local';v['loss']=s.LOSS
 v['storage_maintenance_wall_s']=sum(s.sealed(p).get('maintenance_wall_s',0.) for p in Path(root).glob('storage_monitor/*'))
 v['storage_wrapper_wall_s']=sum(s.sealed(p)['wrapper_wall_s'] for p in Path(root).glob('storage_monitor/*'))
 v['storage_wall_note']='Wrapper wall overlaps controller/API/native wall; maintenance is separate. Do not sum overlapping scopes.'
 v['compacted_slots']=len(list(Path(root).glob('compact_storage/*/generation_*/slot_*/commit.json')))
 v['pruned_slots']=len(list(Path(root).glob('compact_storage/*/generation_*/slot_*/pruned.json')))
 return v

def review(root):
 verify(root)
 with identity(),compact_access(root):return api.review(root)

def maintain(root,*,fault=None,guard=None):
 m=verify(root);done=[];guard=guard or s.Guard(root,policy(root))
 with identity(),compact_access(root):
  for method in old.METHODS:
   for row in old.rows(root,method):
    slot=old.directory(root,method,row['generation'],row['index'])
    if row['category']=='infrastructure_error' or row.get('record_kind')=='administrative_closure':continue
    proof=old.proof(root,row) if row['complete'] else None
    retention.build(root,slot,proof=proof,policy=policy(root),guard=guard,fault=fault)
    if m['storage']['pruning_enabled']:retention.prune(root,slot,enabled=True,fault=fault)
    done.append(row['slot_id'])
 return done

def _checkpoint_observations(root):
 observations=[]
 for cp in Path(root).glob('*/generation_*/slot_*/evaluation/0000_*/checkpoint_v2/manifest.json'):
  try:
   e=s.read(cp);h=old.pilot.store.read(cp,e['payload']['identity'],old.physical.engine.HandoffHomePolicy().compile(s.read(cp.parents[2]/'candidates/0000.json'))[0]['schedule']['actions'])
   observations.append(dict(path=str(cp),verified=True,sha256=s.sha(cp),state=h['state'],consumed=h['consumed']))
  except Exception as exc:observations.append(dict(path=str(cp),verified=False,reason=str(exc)))
 return observations

def pause_receipt(root,value):
 root=Path(root);event=root/'storage_pauses'/str(time.time_ns());s.publish(event,value)
 # Only the new protocol's control pointer is mutable; every receipt remains immutable.
 old.pilot.store._atomic(root/'storage_pause.json',event.read_bytes())

def resume(root,method,*,through=0,execute=False,technical=False,free=None,fault=None,**kwargs):
 root=Path(root).resolve()
 if not execute or method not in old.METHODS or not 0<=through<20:raise ValueError('explicit_execution_required')
 with old.api.lock(root):
  m=verify(root);pause=root/'storage_pause.json'
  blocked=api.blocked_batch(root)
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
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','review','resume','maintain'));p.add_argument('--root',required=True,type=Path);p.add_argument('--method',choices=old.METHODS);p.add_argument('--through',type=int,default=0);p.add_argument('--execute',action='store_true');p.add_argument('--policy',type=Path);p.add_argument('--enable-compact-pruning',action='store_true');a=p.parse_args()
 with old.physical.source.previous.prior.previous.frozen.integrity_cache():
  if a.mode=='prepare':prepare(a.root,storage_policy=s.Policy(**s.read(a.policy)) if a.policy else None,enable_pruning=a.enable_compact_pruning);v=status(a.root)
  elif a.mode=='verify':verify(a.root);v=status(a.root)
  elif a.mode=='review':v=review(a.root)
  elif a.mode=='status':verify(a.root);v=status(a.root)
  elif a.mode=='maintain':
   if not a.execute:p.error('--execute required')
   with old.api.lock(a.root):v=maintain(a.root)
  else:v=resume(a.root,a.method,through=a.through,execute=a.execute)
 print(json.dumps(v,indent=2))
if __name__=='__main__':main()
