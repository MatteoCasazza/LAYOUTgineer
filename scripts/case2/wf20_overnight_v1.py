"""Sequential single-method WF20 orchestration. No pause clearing or automatic retry."""
import argparse,contextlib,datetime,hashlib,io,json,os,sys,time,math
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
VERSION='WF20_single_method_overnight_v1';METHODS=('random','ga','base','rcp');LOG_CAP=128*1024


def read(path):
 value=json.loads(Path(path).read_text(encoding='utf8'));return value.get('payload',value)


def put(path,value):
 path=Path(path);path.parent.mkdir(parents=True,exist_ok=True);tmp=path.with_name(path.name+'.tmp')
 with tmp.open('w',encoding='utf8',newline='\n') as f:json.dump(value,f,ensure_ascii=True,sort_keys=True,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
 os.replace(tmp,path) # Only this orchestrator's external logs, never campaign artifacts.


class Log(io.TextIOBase):
 def __init__(self,path,console,cap=LOG_CAP):self.file=Path(path).open('wb');self.console=console;self.cap=cap;self.used=0;self.dropped=0;self.line=''
 def write(self,text):
  raw=text.encode('utf8',errors='replace');part=raw[:max(0,self.cap-self.used)];part=part.decode('utf8',errors='ignore').encode('utf8');self.file.write(part);self.file.flush();self.used+=len(part);self.dropped+=len(raw)-len(part)
  for piece in text.splitlines(keepends=True):
   self.line=(self.line+piece)[-8192:]
   if piece.endswith(('\n','\r')):
    try:
     v=json.loads(self.line)
     if isinstance(v,dict) and (v.get('event') in ('API_attempt','API_result','slot_start') or all(k in v for k in ('method','iteration','slot','category'))):
      out={k:v[k] for k in ('event','method','iteration','slot','session','attempt','status','category','wall_s','complete','best_J') if k in v};self.console.write(json.dumps(out)+'\n');self.console.flush()
    except (ValueError,TypeError):pass
    self.line=''
  return len(text)
 def flush(self):
  if not self.file.closed:self.file.flush()
 def close(self):
  if not self.file.closed:self.file.close()


@contextlib.contextmanager
def lock(path):
 path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
 with path.open('a+b') as f:
  if f.tell()==0:f.write(b'0');f.flush()
  f.seek(0)
  if os.name=='nt':
   import msvcrt
   try:msvcrt.locking(f.fileno(),msvcrt.LK_NBLCK,1)
   except OSError:raise RuntimeError('overnight_controller_already_running') from None
   try:yield
   finally:f.seek(0);msvcrt.locking(f.fileno(),msvcrt.LK_UNLCK,1)
  else:
   import fcntl
   try:fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
   except OSError:raise RuntimeError('overnight_controller_already_running') from None
   try:yield
   finally:fcntl.flock(f,fcntl.LOCK_UN)


class Driver:
 def __init__(self,root):
  sys.path[:0]=[str(ROOT/'scripts/case2'),str(ROOT/'src')]
  import recover_wf20_API_exhaustion_v1 as runner
  self.runner=runner;self.root=Path(root);self.manifest=read(self.root/'manifest.json')
 def verify(self):self.runner.verify(self.root)
 def status(self):return self.runner.status(self.root)
 def rows(self):
  out={}
  for method in METHODS:
   out[method]=[]
   for p in sorted((self.root/method).glob('generation_*/slot_*/summary.json')):
    row=read(p);out[method].append({k:row.get(k) for k in ('slot_id','generation','index','candidate_sha256','category','complete','J')}|{'summary_sha256':hashlib.sha256(p.read_bytes()).hexdigest()})
  return out
 def hazards(self):
  if not (self.root/'CANCEL').exists() or (self.root/'CANCEL').read_bytes()!=self.runner.FENCE:return 'controller_fence_missing_or_changed'
  patterns=('journal/journal_pending.json','*/generation_*/api_sessions/session_*/journal_pending.json','*/generation_*/slot_*/evaluation/0000_*/session_*/journal_pending.json')
  if any(list(self.root.glob(pattern)) for pattern in patterns):return 'journal_pending_requires_review'
  for p in self.root.glob('*/generation_*/slot_*'):
   if (p/'summary.json').exists():continue # Historical pruned checkpoints are not active work.
   if (p/'evaluation_started.json').exists() or (p/'physical_started.json').exists():return 'unsealed_evaluation_requires_review'
   if (p/'encoding_started.json').exists() and not (p/'encoding.json').exists():return 'uncertain_encoding_requires_review'
 def retained(self,method,g):
  return all((self.root/'compact_storage'/method/f'generation_{g:03d}'/f'slot_{i:03d}'/name).exists() for i in range(4) for name in ('commit.json','pruned.json'))
 def resume(self,method,g):self.runner.resume(self.root,method,through=g,execute=True)
 def cache(self):return self.runner.old.physical.source.previous.prior.previous.frozen.integrity_cache()


def blocked(driver,state):
 for key in ('halt','storage_pause','API_state','unknown_invocations'):
  if state.get(key):return key
 if state.get('recovery',{}).get('state')!='retry_complete':return 'GA_recovery_not_complete'
 if state['consumed']!=state['sealed']:return 'unsealed_slots_require_review'
 if state['wall_s']>=driver.manifest['wall_limit_s']:return 'global_cooperative_wall_limit'
 return driver.hazards()


def generation(rows,through):
 for g in range(through+1):
  current=[r for r in rows if r['generation']==g]
  if not current:return g
  if len(current)!=4 or {r['index'] for r in current}!=set(range(4)):raise ValueError('partial_or_duplicate_generation_requires_review')
 return None


def compact_state(state):
 v={k:state.get(k) for k in ('planned','consumed','sealed','wall_s','compacted_slots','pruned_slots')}
 for name,keys in [('API_state',('method','generation','state','sessions','maximum_sessions','requires_explicit_decision','pending_unconsumed_slots')),('storage_pause',('reason','phase','automatic_resume_allowed')),('halt',('reason','method','generation','slot'))]:
  value=state.get(name);v[name]={k:value[k] for k in keys if k in value} if value else None
 unknown=state.get('unknown_invocations',[]);v['unknown_invocations']=list(unknown)[:8];v['unknown_invocation_count']=len(unknown);return v


def run(root,method,through,logs,*,max_hours=10,driver=None,clock=time.monotonic,console=None,lock_path=None):
 if method not in METHODS or not 0<=through<20 or not math.isfinite(max_hours) or max_hours<=0:raise ValueError('explicit_valid_method_budget_required')
 root=Path(root).resolve();logs=Path(logs).resolve()
 if logs==root or root in logs.parents:raise ValueError('logs_must_be_outside_campaign')
 console=console or sys.stdout;started=clock();name=datetime.datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+str(os.getpid())+'_'+str(time.time_ns())
 folder=logs/name;folder.mkdir(parents=True,exist_ok=False)
 lock_path=lock_path or ROOT/'logs/case2/wf20_overnight_v1_locks'/(hashlib.sha256(str(root).lower().encode()).hexdigest()+'.lock')
 acquired=False
 record=dict(version=VERSION,root=str(root),method=method,through=through,max_hours=max_hours,completed_generations=[],log=str(folder),stop_reason=None,exit_code=None)
 def finish(reason,code,state=None):
  record.update(stop_reason=reason,exit_code=code,elapsed_wall_s=clock()-started)
  if state is not None:record['campaign']=compact_state(state)
  put(folder/'summary.json',record)
  if acquired:put(logs/'latest.json',record)
  console.write(json.dumps(dict(event='overnight_stop',reason=reason,exit_code=code,log=str(folder)))+'\n');console.flush();return record
 try:
  with lock(lock_path):
   acquired=True;put(logs/'latest.json',record)
   # Import once; no CLI output dumps, process restart or subprocess relaunch.
   driver=driver or Driver(root)
   put(folder/'plan.json',dict(version=VERSION,script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),root=str(root),method=method,through=through,max_hours=max_hours,original_method_execution_order=driver.manifest.get('method_execution_order'),schedule='Explicit requested operational deviation: consecutive generations of one method; own histories/seeds/physical budgets unchanged. Global wall priority can disadvantage methods run later.',global_wall_limit_s=driver.manifest['wall_limit_s'],log_cap_per_generation_bytes=LOG_CAP,automatic_pause_retries=False))
   with driver.cache():driver.verify();state=driver.status()
   while True:
    reason=blocked(driver,state)
    if reason:return finish(reason,2,state)
    if clock()-started>=max_hours*3600:return finish('local_cooperative_wall_limit',0,state)
    before=driver.rows();before_sealed=state['sealed']
    if sum(len(v) for v in before.values())!=before_sealed:return finish('state_changed_before_generation',2,state)
    if any(not driver.retained(m,k) for m in METHODS for k in {r['generation'] for r in before[m]}):return finish('compact_retention_not_closed',2,state)
    g=generation(before[method],through)
    if g is None:return finish('completed_through_requested_generation',0,state)
    if any(r.get('category')=='infrastructure_error' for r in before[method]):return finish('infrastructure_error_requires_review',2,state)
    put(folder/f'g{g:02d}_intent.json',dict(method=method,generation=g,before=compact_state(state),started_unix_s=time.time()))
    console.write(json.dumps(dict(event='overnight_generation_start',method=method,generation=g,sealed=state['sealed'],wall_s=state['wall_s']))+'\n');console.flush()
    output=Log(folder/f'g{g:02d}.log',console)
    try:
     with contextlib.redirect_stdout(output),contextlib.redirect_stderr(output),driver.cache():
      driver.resume(method,g)
      driver.verify() # Mandatory verification even when the invocation returned a pause.
      state=driver.status()
    finally:
     output.close();put(folder/f'g{g:02d}_log.json',dict(stored_bytes=output.used,dropped_bytes=output.dropped,cap_bytes=LOG_CAP))
    after=driver.rows();reason=blocked(driver,state)
    put(folder/f'g{g:02d}_verified.json',dict(verification='PASS',after=compact_state(state)))
    if reason and reason!='global_cooperative_wall_limit':return finish(reason,2,state)
    current=[r for r in after[method] if r['generation']==g]
    if any(after[m]!=before[m] for m in METHODS if m!=method):return finish('unexpected_other_method_change',2,state)
    if [r for r in after[method] if r['generation']!=g]!=before[method]:return finish('unexpected_selected_history_change',2,state)
    if len(current)!=4 or {r['index'] for r in current}!=set(range(4)) or state['sealed']!=before_sealed+4:
     return finish('generation_incomplete_or_unexpected_accounting',2,state)
    if any(r['category']=='infrastructure_error' for r in current):return finish('infrastructure_error_requires_review',2,state)
    if not driver.retained(method,g):return finish('compact_retention_not_closed',2,state)
    record['last_sealed']=state['sealed'];record['completed_generations'].append(g)
    put(folder/f'g{g:02d}_done.json',dict(method=method,generation=g,slots=current,after=compact_state(state)))
    put(folder/'summary.json',record);put(logs/'latest.json',record)
    console.write(json.dumps(dict(event='overnight_generation_done',method=method,generation=g,sealed=state['sealed'],wall_s=state['wall_s']))+'\n');console.flush()
 except KeyboardInterrupt:return finish('operator_interrupt_no_automatic_restart',130)
 except BaseException as exc:
  record['exception_type']=type(exc).__name__ # Do not log arbitrary provider exception bodies or credentials.
  return finish('exception_or_verification_failure',1)


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('run','check'));p.add_argument('--root',type=Path,required=True);p.add_argument('--method',choices=METHODS,required=True);p.add_argument('--through',type=int,choices=range(20),default=19);p.add_argument('--max-hours',type=float,default=10);p.add_argument('--logs',type=Path,default=ROOT/'logs/case2/wf20p2r2_night_v1');p.add_argument('--execute',action='store_true');a=p.parse_args()
 if a.mode=='check':
  d=Driver(a.root)
  with d.cache():d.verify();v=d.status()
  print(json.dumps(dict(verification='PASS',stop_reason=blocked(d,v),next_generation=generation(d.rows()[a.method],a.through),campaign=compact_state(v)),indent=2));return
 if not a.execute:p.error('--execute required; no work started')
 result=run(a.root,a.method,a.through,a.logs,max_hours=a.max_hours);raise SystemExit(result['exit_code'])
if __name__=='__main__':main()
