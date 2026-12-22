"""One versioned infrastructure retry for WF20 Random g3/s0 native fault.

Explicit retry --execute only; no automatic physical retry or API recovery.
Original roots and frozen scientific code are never modified. A lost invocation
is conservatively charged once using the recorded Windows fault time; this is
an upper-bound administrative receipt, never an invented measured receipt.
"""
import argparse,contextlib,datetime,hashlib,json,math,os,shutil,sys,time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import recover_wf20_API_exhaustion_v1 as base
import wf20_independent_methods_recovery_v1 as independent
import wf20_overnight_v1 as overnight
from thesis.experiments import wf20_maintenance_optimized_v1 as optimized
s=base.s;campaign=base.campaign;old=base.old
VERSION='WF20_native_crash_Random_g3s0_recovery_v1'
REL=Path('random/generation_003/slot_000');SLOT='random/g3/s0'
FENCE=b'WF20 native crash recovery controller required; use recover_wf20_native_crash_v1.py\n'
METHODS=independent.METHODS
Log=overnight.Log;lock=overnight.lock;put=overnight.put;read=overnight.read;compact_state=overnight.compact_state;LOG_CAP=overnight.LOG_CAP


def control(root):return Path(root)/'ncr1'
def data(p):return base.prior.data(p)
def inventory(root):return {p.relative_to(root).as_posix():s.sha(p) for p in sorted(Path(root).rglob('*')) if p.is_file()}
def claim_path(source,inventory_sha,candidate_sha):
 # Claim identity follows the logical slot/fault, not mutable monitor bytes.
 key=hashlib.sha256((str(Path(source).resolve()).lower()+'|'+SLOT+'|247999|'+candidate_sha).encode()).hexdigest()
 return ROOT/'logs/case2/wf20_native_crash_retry_claims_v1'/(key+'.json')

def claim_value(root,m):
 return dict(owner_root=str(Path(root).resolve()).lower(),source_inventory_sha256=m['source_inventory_sha256'],candidate_sha256=m['candidate_sha256'],slot_id=SLOT,maximum_retry_calls=1,driver_sha256=m['driver_sha256'])

def controller_sources(event,technical):
 if technical and 'controller_directory' not in event:return {}
 folder=Path(event.get('controller_directory',ROOT/'logs/case2/wf20_random_g3_g19_v2/20261106_083430_29320_1793950470694459600')).resolve()
 if not technical and not folder.is_relative_to(ROOT/'logs/case2'):raise ValueError('controller_log_scope')
 files=[p for p in sorted(folder.iterdir()) if p.is_file()]+[folder.parent/'latest.json']
 return {str(p):dict(archive=str(Path('original_controller')/p.name),sha256=s.sha(p),bytes=p.stat().st_size) for p in files}

def mapped(name):
 rel=Path(name)
 if rel.is_relative_to(REL):
  tail=rel.relative_to(REL)
  if tail.parts[0] in ('evaluation','evaluation_started.json','physical_started.json'):
   return Path('ncr1/original_attempt')/tail
 return rel


def validate_attempt(root,event,*,archived=False):
 root=Path(root);slot=root/REL;attempt=control(root)/'original_attempt' if archived else slot
 enc=s.sealed(slot/'encoding.json');raw=s.sealed(slot/'raw.json')
 if not enc['admitted'] or s.digest(enc['candidate'])!=enc['candidate_sha256'] or s.digest(enc['genotype'])!=enc['genotype_sha256'] or raw['genotype']!=enc['genotype']:raise ValueError('candidate_genotype_binding')
 if raw['method']!='random' or raw['raw_id']!=12 or raw['seed']!=1707 or raw['iteration_index_0_based']!=12:raise ValueError('original_Random_proposal_required')
 marker=s.sealed(attempt/'evaluation_started.json')
 if s.sha(attempt/'evaluation/manifest.json')!=marker['candidate_manifest_sha256'] or data(attempt/'evaluation/candidates/0000.json')!=enc['candidate']:raise ValueError('physical_input_binding')
 native=next((attempt/'evaluation').glob('0000_*'))
 cp=native/'checkpoint_v2/manifest.json'
 from thesis.benchmarks import case2_cycle_checkpoint_v2 as store
 canonical,_,_=old.physical.engine.HandoffHomePolicy().compile(enc['candidate'])
 env=s.read(cp);h=store.read(cp,env['payload']['identity'],canonical['schedule']['actions'])
 if h['identity']['input_candidate_sha256']!=enc['candidate_sha256'] or h['identity']['seed']!=7 or h['next_action_index']!=4:raise ValueError('checkpoint_candidate_seed_boundary')
 if h['completed_action_ids']!=['P4','P1','P2','handoff_HOME_Fanuc_before_P3']:raise ValueError('unexpected_checkpoint_prefix')
 if h['identity']['budgets']['candidate']['max_wall_time_s']!=1800 or h['identity']['budgets']['task']['max_wall_time_s']!=600:raise ValueError('physical_budget_changed')
 from journal_windows_v2 import Journal
 for folder in (root/'journal',native/'session_000'):
  if (folder/'journal_pending.json').exists():raise ValueError('pending_journal')
  _,_,last=Journal._prefix(None,(folder/'progress.jsonl').read_bytes())
  if last!=data(folder/'status.json')['last_progress']:raise ValueError('journal_binding')
 last=data(native/'session_000/status.json')['last_progress'];cost=last['cost']
 if last.get('scope')!='P3' or 'candidate_rank' not in last['message']:raise ValueError('unexpected_interrupted_action')
 if any(cost[k]<h['consumed'][k] for k in h['consumed']):raise ValueError('nonmonotonic_observed_work')
 if event['PID']!=29320 or event['exception']!='0xC0000005' or event['module']!='pybullet.cp310-win_amd64.pyd' or event['record_id']!=247999:raise ValueError('explicit_native_fault_evidence_required')
 if event.get('clock_changes_in_window',True):raise ValueError('clock_change_review_required')
 inv=root/'invocations'/event['invocation'];start=s.sealed(inv/'start.json')
 if start['method']!='random':raise ValueError('invocation_method')
 end=event['fault_event_unix_s'];observed=datetime.datetime.fromisoformat(last['utc']).timestamp()
 if not start['started_unix_s']<=observed<=end or not 0<end-start['started_unix_s']<1800:raise ValueError('event_time_not_bounded')
 charge=math.ceil(end-start['started_unix_s'])+1
 return dict(slot_id=SLOT,candidate_sha256=enc['candidate_sha256'],genotype_sha256=enc['genotype_sha256'],checkpoint_sha256=s.sha(cp),checkpoint_consumed=h['consumed'],observed_work_lower_bound=cost,observed_work_scope='Last durable journal observation; unobserved final work is unknown.',charged_invocation_wall_upper_s=charge,wall_exact=False,wall_basis='ceil(Windows Application Error 1000 time - invocation start Unix time) + 1s; confirmed no clock changes in interval; event is emitted after the fault.',physical_wall_lower_s=cost['wall_time_s'],physical_wall_upper_s=charge,terminal_metrics=None,new_proposals=0,category='native_access_violation',event=event)


def prepare(source,root,event_file,*,copied=False):
 source=Path(source).resolve();root=Path(root).resolve();event=data(event_file)
 if (control(root)/'manifest.json').exists():verify(root);return status(root)
 if source==root or source in root.parents or root in source.parents:raise ValueError('separate_root_required')
 attempt=validate_attempt(source,event) # Fail closed before any copy or administrative write.
 base.verify(source);state=base.status(source)
 if (source/'CANCEL').exists() or state['halt'] or state['storage_pause'] or state['consumed']!=state['sealed']+1:raise ValueError('unexpected_source_state')
 if not s.sealed(source/'manifest.json')['technical_fake_only'] and state['sealed']!=164:raise ValueError('source_164_sealed_required')
 independent.isolated_pause(source,'random')
 unknown=[p.parent.name for p in source.glob('invocations/*/start.json') if not p.with_name('finish.json').exists()]
 if unknown!=[event['invocation']]:raise ValueError('exactly_one_original_open_invocation_required')
 if list(source.rglob('journal_pending.json')) or any(p.parent!=source/REL and not p.with_name('summary.json').exists() for p in source.glob('*/generation_*/slot_*/physical_started.json')):raise ValueError('other_uncertain_work')
 inv=inventory(source)
 if os.name=='nt' and any(max(len(str(root/mapped(n))),len(str(root/n)))>=260 for n in inv):raise ValueError('recovery_root_path_too_long_before_any_mutation')
 if root.exists():
  if not copied or inventory(root)!=inv:raise ValueError('fresh_or_verified_byte_identical_copy_required')
 else:
  if shutil.disk_usage(root.parent).free<8*s.GIB+sum(p.stat().st_size for p in source.rglob('*') if p.is_file()):raise ValueError('copy_disk_margin')
  root.mkdir()
  for n in inv:
   dest=s.inside(root,n);dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(s.inside(source,n),dest)
 c=control(root);c.mkdir()
 # Move only the PRIVATE copy's interrupted attempt into an immutable archive.
 # Both resolved targets are explicitly confined to the new recovery root.
 for name in ('evaluation','evaluation_started.json','physical_started.json'):
  src=root/REL/name;dest=c/'original_attempt'/name
  if not src.resolve().is_relative_to(root) or not dest.resolve().is_relative_to(root):raise ValueError('archive_path_escape')
  dest.parent.mkdir(parents=True,exist_ok=True);os.replace(src,dest)
 external=controller_sources(event,s.sealed(source/'manifest.json')['technical_fake_only'])
 for name,ref in external.items():
  dest=s.inside(c,ref['archive']);dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(name,dest)
 s.publish(c/'external_inventory.json',external)
 s.publish(c/'source_inventory.json',inv);s.publish(c/'crash_event.json',event);s.publish(c/'original_attempt.json',attempt)
 m=dict(benchmark_logical_root=str(source),explicitly_authorized_infrastructure_retry=True,authorization_basis='User instruction 2026-11-06: one 1800s infrastructure retry, same proposal, lost work charged separately to original global wall.',version=VERSION,driver_sha256=s.sha(Path(__file__)),maintenance_sha256=s.sha(Path(optimized.__file__)),source_root=str(source),source_inventory_sha256=s.sha(c/'source_inventory.json'),external_inventory_sha256=s.sha(c/'external_inventory.json'),crash_event_sha256=s.sha(c/'crash_event.json'),original_attempt_sha256=s.sha(c/'original_attempt.json'),source_manifest_sha256=s.sha(source/'manifest.json'),candidate_sha256=attempt['candidate_sha256'],genotype_sha256=attempt['genotype_sha256'],technical_fake_only=s.sealed(source/'manifest.json')['technical_fake_only'],planned=320,new_proposals=0,maximum_retry_calls=1,physical_budget_per_attempt_s=[120,600,1800],planning_seed=7,wall_limit_s=432000,past_controller_wall_s=state['wall_s'],charged_lost_invocation_wall_s=attempt['charged_invocation_wall_upper_s'],source_sealed=state['sealed'],exception='Explicitly authorized one cold infrastructure retry of the SAME consumed logical proposal, not best-of-multiple. Original lost attempt has null fitness and remains archived. Per-attempt physical caps unchanged. Lost invocation conservatively charged once; global wall never reset.',checkpoint_resume_qualified=False,checkpoint_resume_reason='Incomplete P3 work is absent from checkpoint and the native process/partial planner is not serialized. Cold retry imports no physical checkpoint or trajectories.')
 m['global_retry_claim_path']=str(claim_path(source,m['source_inventory_sha256'],m['candidate_sha256']))
 s.publish(c/'manifest.json',m)
 s.publish(root/'invocations'/event['invocation']/'finish.json',dict(wall_s=m['charged_lost_invocation_wall_s'],wall_exact=False,record_kind='administrative_native_fault_closure',source_event_sha256=s.sha(c/'crash_event.json'),upper_bound=True,measured_receipt=False))
 (root/'CANCEL').write_bytes(FENCE)
 from journal_windows_v2 import Journal
 Journal(root/'journal').write('native_fault_recovery_prepared',version=VERSION,slot_id=SLOT,driver_sha256=m['driver_sha256'],original_attempt_sha256=s.sha(c/'original_attempt.json'),charged_lost_wall_s=m['charged_lost_invocation_wall_s'],wall_exact=False,new_proposals=0,maximum_retry_calls=1)
 if inventory(source)!=inv:raise ValueError('source_changed_during_prepare')
 verify(root);v=status(root);old.atomic_json(root/'progress.json',v);return v


def verify(root):
 root=Path(root).resolve();c=control(root);m=s.sealed(c/'manifest.json')
 if m['version']!=VERSION or m['driver_sha256']!=s.sha(Path(__file__)) or m['maintenance_sha256']!=s.sha(Path(optimized.__file__)) or m['maximum_retry_calls']!=1 or m['planned']!=320:raise ValueError('native_recovery_identity')
 if s.sha(c/'source_inventory.json')!=m['source_inventory_sha256'] or s.sha(c/'crash_event.json')!=m['crash_event_sha256'] or s.sha(c/'original_attempt.json')!=m['original_attempt_sha256']:raise ValueError('source_inventory_or_attempt_changed')
 if s.sha(c/'external_inventory.json')!=m['external_inventory_sha256']:raise ValueError('external_inventory_changed')
 for name,ref in s.sealed(c/'external_inventory.json').items():
  if s.sha(Path(name))!=ref['sha256'] or s.sha(s.inside(c,ref['archive']))!=ref['sha256']:raise ValueError('controller_log_provenance_changed')
 source=Path(m['source_root']);inv=s.sealed(c/'source_inventory.json')
 if inventory(source)!=inv:raise ValueError('original_source_changed')
 mutable={'progress.json','journal/progress.jsonl','journal/status.json','CANCEL'}
 for name,h in inv.items():
  if name not in mutable and s.sha(s.inside(root,mapped(name)))!=h:raise ValueError('imported_history_changed:'+name)
 if s.sha(root/'manifest.json')!=m['source_manifest_sha256'] or not (root/'journal/progress.jsonl').read_bytes().startswith((source/'journal/progress.jsonl').read_bytes()):raise ValueError('scientific_manifest_or_journal_changed')
 attempt=s.sealed(c/'original_attempt.json');event=s.sealed(c/'crash_event.json')
 if m['candidate_sha256']!=attempt['candidate_sha256'] or m['genotype_sha256']!=attempt['genotype_sha256'] or m['charged_lost_invocation_wall_s']!=attempt['charged_invocation_wall_upper_s']:raise ValueError('recovery_candidate_or_charge_changed')
 if m['new_proposals']!=0 or m['physical_budget_per_attempt_s']!=[120,600,1800] or m['planning_seed']!=7 or m['wall_limit_s']!=432000 or not m['explicitly_authorized_infrastructure_retry']:raise ValueError('recovery_protocol_budget_changed')
 if m['past_controller_wall_s']!=sum(s.sealed(p)['wall_s'] for p in source.glob('invocations/*/finish.json')):raise ValueError('past_wall_changed')
 if validate_attempt(root,event,archived=True)!=attempt:raise ValueError('original_attempt_binding')
 receipt=s.sealed(root/'invocations'/event['invocation']/'finish.json')
 if receipt['wall_s']!=m['charged_lost_invocation_wall_s'] or receipt['wall_exact'] is not False or receipt['source_event_sha256']!=s.sha(c/'crash_event.json'):raise ValueError('lost_wall_accounting_changed')
 reservation=c/'retry_reserved.json'
 claim=claim_path(source,m['source_inventory_sha256'],m['candidate_sha256'])
 if str(claim)!=m['global_retry_claim_path']:raise ValueError('global_retry_claim_path_changed')
 if claim.exists() and s.sealed(claim)!=claim_value(root,m):raise ValueError('retry_claimed_by_other_root_or_changed')
 if reservation.exists() and not claim.exists():raise ValueError('global_retry_claim_missing')
 if reservation.exists():
  r=s.sealed(reservation)
  if r['candidate_sha256']!=m['candidate_sha256'] or r['maximum_new_calls']!=1 or r['new_proposals']!=0 or r['slot_id']!=SLOT:raise ValueError('retry_reservation_changed')
 done=c/'retry_done.json'
 if done.exists() and s.sealed(done)['summary_sha256']!=s.sha(root/REL/'summary.json'):raise ValueError('retry_done_binding')
 base.verify(root)
 row=root/REL/'summary.json'
 if row.exists():
  value=s.sealed(row)
  if value['candidate_sha256']!=m['candidate_sha256'] or not value['native_fault_retry'] or not value['algorithmic_proposal_consumed_once'] or value['lost_attempt_reference']!=str(c/'original_attempt.json'):raise ValueError('retry_result_identity')
 return m


def status(root):
 root=Path(root).resolve();m=s.sealed(control(root)/'manifest.json');v=base.status(root);row=root/REL/'summary.json'
 phase='retry_complete' if row.exists() and s.sealed(row)['category']!='infrastructure_error' else 'retry_infrastructure_error_requires_review' if row.exists() else 'retry_uncertain_or_pending_requires_review' if (control(root)/'retry_reserved.json').exists() else 'retry_ready_not_started'
 v['native_recovery']=dict(version=VERSION,state=phase,slot_id=SLOT,new_proposals=0,maximum_retry_calls=1,retry_reserved=(control(root)/'retry_reserved.json').exists(),source_sealed=m['source_sealed'],charged_lost_invocation_wall_s=m['charged_lost_invocation_wall_s'],wall_exact=False,physical_attempts_including_native_fault=v['methods']['random']['physical_entries']+1,original_source_preserved=True,checkpoint_used_for_retry=False)
 return v


class RetrySealed(BaseException):pass


@contextlib.contextmanager
def execution(root,*,only_retry=False,fault=None):
 root=Path(root).resolve();fence=root/'CANCEL'
 if not fence.exists() or fence.read_bytes()!=FENCE:raise ValueError('native_recovery_fence_required')
 with base.scope(),patch.object(base.prior,'FENCE',FENCE),base.prior.execution(root):
  base_put=campaign.api._BASE_PUT;base_seal=old.seal_slot;base_physical=old.physical_once
  def put_slot(path,value):
   if Path(path)==root/REL/'summary.json':
    attempt=s.sealed(control(root)/'original_attempt.json')
    value=dict(value,native_fault_retry=True,physical_attempt_number=2,algorithmic_proposal_consumed_once=True,lost_attempt_reference=str(control(root)/'original_attempt.json'),lost_physical_wall_lower_s=attempt['physical_wall_lower_s'],lost_physical_wall_upper_s=attempt['physical_wall_upper_s'],lost_invocation_wall_s=attempt['charged_invocation_wall_upper_s'],lost_wall_exact=False,effective_result_policy='Only this single retry is the effective result. Original fault has no M/A/J; no best-of selection.')
   return base_put(path,value)
  def physical(*args,**kw):
   if only_retry and args[1:4]!=('random',3,0):raise ValueError('single_physical_retry_scope')
   result=base_physical(*args,**kw)
   if fault:fault('after_physical')
   return result
  def seal(*args,**kw):
   if only_retry and args[1:4]!=('random',3,0):raise ValueError('single_retry_scope')
   result=base_seal(*args,**kw)
   if only_retry:raise RetrySealed()
   return result
  with patch.object(campaign.api,'_BASE_PUT',put_slot),patch.object(old,'seal_slot',seal),patch.object(old,'physical_once',physical),patch.object(independent,'maintain',optimized.maintain):yield


def durable(root):
 child=Path(root)/REL/'evaluation';paths=list(child.glob('0000_*/compact_000.json'))
 if not (child/'state.json').exists() or len(paths)!=1:return False
 state=data(child/'state.json')
 return state.get('active') is None and state.get('finished') and bool(data(child/'results.json')['rows']) and s.sealed(paths[0])['metadata']['input_candidate_sha256']==s.sealed(control(root)/'manifest.json')['candidate_sha256']


def finalize(root):
 row=Path(root)/REL/'summary.json'
 if row.exists():
  s.publish(control(root)/'retry_done.json',dict(summary_sha256=s.sha(row),new_proposals=0,maximum_retry_calls=1))
  if s.sealed(row)['category']!='infrastructure_error':
   with old.api.lock(root),base.scope():optimized.maintain(root)
 return status(root)


def retry(root,*,execute=False,technical=False,evaluate=None,free=None,fault=None):
 root=Path(root).resolve();m=verify(root)
 if not execute or technical!=m['technical_fake_only'] or (not technical and any(x is not None for x in (evaluate,free,fault))):raise ValueError('explicit_physical_retry_mode_required')
 if (root/REL/'summary.json').exists():return finalize(root)
 v=status(root);reservation=control(root)/'retry_reserved.json'
 if v['halt'] or v['storage_pause'] or v['unknown_invocations'] or v['wall_s']>=m['wall_limit_s']:return v
 independent.isolated_pause(root,'random')
 before=independent.paused_inventory(root)
 if reservation.exists():
  if not durable(root):return v # Never a second physical retry, even after another crash.
  with old.api.lock(root),campaign.identity(),campaign.compact_access(root),campaign.api.scope():
   inv=root/'invocations'/('native_recovered_seal_'+str(time.time_ns()));s.publish(inv/'start.json',dict(method='random',started_unix_s=time.time()));tick=time.perf_counter()
   try:
    with execution(root,only_retry=True,fault=fault):
     try:old.seal_slot(root,'random',3,0,s.sealed(root/REL/'encoding.json'),old.extract_physical(root/REL,root/REL/'evaluation',True),time.perf_counter())
     except RetrySealed:pass
   finally:s.publish(inv/'finish.json',dict(wall_s=time.perf_counter()-tick))
 else:
  with old.api.lock(root):
   if (root/REL/'evaluation').exists() or (root/REL/'evaluation_started.json').exists() or (root/REL/'physical_started.json').exists():raise ValueError('unexpected_unreserved_physical_entry')
   s.Guard(root,campaign.policy(root),free=free).check('batch')
   s.publish(Path(m['global_retry_claim_path']),claim_value(root,m))
   s.publish(reservation,dict(slot_id=SLOT,candidate_sha256=m['candidate_sha256'],maximum_new_calls=1,new_proposals=0,started_unix_s=time.time()))
   if fault:fault('after_retry_reservation')
   with execution(root,only_retry=True,fault=fault),patch.object(old.api,'lock',lambda p:contextlib.nullcontext()):
    try:independent.compact_resume(root,'random',through=3,execute=True,technical=technical,evaluate=evaluate,free=free,fault=fault)
    except RetrySealed:pass
 if independent.paused_inventory(root)!=before:raise ValueError('RCP_pause_changed')
 verify(root);return finalize(root)


def blocked(driver,state):
 if state['native_recovery']['state']!='retry_complete':return 'native_recovery_requires_explicit_retry_or_review'
 return independent.blocked(driver,state)


def next_generation(rows,through):
 for g in range(through+1):
  current=[r for r in rows if r['generation']==g]
  if not current:return g
  if g==3 and len(current)<4 and {r['index'] for r in current}==set(range(len(current))):return g
  if len(current)!=4 or {r['index'] for r in current}!=set(range(4)):raise ValueError('unexpected_partial_or_duplicate_generation')
 return None


def resume(root,method,*,through,execute=False):
 root=Path(root).resolve();verify(root);driver=Driver(root,method);v=status(root)
 if not execute or method not in METHODS:raise ValueError('explicit_method_required')
 if blocked(driver,v):return v
 with old.api.lock(root):
  v=status(root)
  if blocked(driver,v):return v
  before=independent.paused_inventory(root)
  with execution(root),patch.object(old.api,'lock',lambda p:contextlib.nullcontext()):independent.compact_resume(root,method,through=through,execute=True)
  if independent.paused_inventory(root)!=before:raise ValueError('RCP_pause_changed')
 verify(root);return status(root)


class Driver(overnight.Driver):
 def __init__(self,root,method):
  super().__init__(root);self.method=method
 def verify(self):return verify(self.root)
 def status(self):return status(self.root)
 def hazards(self):
  if not (self.root/'CANCEL').exists() or (self.root/'CANCEL').read_bytes()!=FENCE:return 'native_recovery_fence_missing'
  # Reuse the original scan after validating our own versioned fence.
  from types import SimpleNamespace
  previous=self.runner;self.runner=SimpleNamespace(FENCE=FENCE)
  try:return super().hazards()
  finally:self.runner=previous
 def retained_rows(self,rows):
  return all((self.root/'compact_storage'/m/f"generation_{r['generation']:03d}"/f"slot_{r['index']:03d}"/n).exists() for m in METHODS+('rcp',) for r in rows[m] for n in ('commit.json','pruned.json'))
 def resume(self,method,g):return resume(self.root,method,through=g,execute=True)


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
   driver=driver or Driver(root,method)
   put(folder/'plan.json',dict(version=VERSION,script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),root=str(root),method=method,through=through,max_hours=max_hours,original_method_execution_order=driver.manifest.get('method_execution_order'),schedule='Explicit requested operational deviation: consecutive generations of one method; own histories/seeds/physical budgets unchanged. Global wall priority can disadvantage methods run later.',global_wall_limit_s=driver.manifest['wall_limit_s'],log_cap_per_generation_bytes=LOG_CAP,automatic_pause_retries=False))
   with driver.cache():driver.verify();state=driver.status()
   while True:
    reason=blocked(driver,state)
    if reason:return finish(reason,2,state)
    if clock()-started>=max_hours*3600:return finish('local_cooperative_wall_limit',0,state)
    before=driver.rows();before_sealed=state['sealed']
    if sum(len(v) for v in before.values())!=before_sealed:return finish('state_changed_before_generation',2,state)
    if not driver.retained_rows(before):return finish('compact_retention_not_closed',2,state)
    g=next_generation(before[method],through)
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
    if any(r not in after[method] for r in before[method]):return finish('unexpected_selected_history_change',2,state)
    if len(current)!=4 or {r['index'] for r in current}!=set(range(4)) or state['sealed']!=before_sealed+4-sum(r['generation']==g for r in before[method]):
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
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','retry','check','run'));p.add_argument('--root',type=Path,required=True);p.add_argument('--source',type=Path);p.add_argument('--event',type=Path);p.add_argument('--copied',action='store_true');p.add_argument('--method',choices=METHODS,default='random');p.add_argument('--through',type=int,choices=range(20),default=19);p.add_argument('--max-hours',type=float,default=10);p.add_argument('--logs',type=Path,default=ROOT/'logs/case2/wf20_native_recovery_v1');p.add_argument('--execute',action='store_true');a=p.parse_args()
 with base.old.physical.source.previous.prior.previous.frozen.integrity_cache():
  if a.mode=='prepare':
   if a.source is None or a.event is None:p.error('--source and --event required')
   v=prepare(a.source,a.root,a.event,copied=a.copied)
  elif a.mode=='retry':v=retry(a.root,execute=a.execute)
  elif a.mode=='run':
   if not a.execute:p.error('--execute required')
   result=run(a.root,a.method,a.through,a.logs,max_hours=a.max_hours);raise SystemExit(result['exit_code'])
  else:
   verify(a.root);v=status(a.root)
   if a.mode=='check':v=dict(verification='PASS',stop_reason=blocked(Driver(a.root.resolve(),a.method),v),next_generation=next_generation(Driver(a.root.resolve(),a.method).rows()[a.method],a.through),campaign=v)
 print(json.dumps(v,indent=2))
if __name__=='__main__':main()
