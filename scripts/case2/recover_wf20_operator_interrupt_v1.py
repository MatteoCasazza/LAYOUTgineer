"""One operator-interrupt retry; metadata-only continuation of ONE WF20 benchmark."""
import argparse,contextlib,copy,json,shutil,sys,time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_campaign_20x4_compact_storage_v2 as campaign
from thesis.experiments import wf20_compact_schema_v2 as s
old=campaign.old
VERSION='WF20_operator_interrupt_recovery_v1';REL=Path('ga/generation_001/slot_000');SLOT='ga/g1/s0'
FENCE=b'WF20 recovery controller required; use recover_wf20_operator_interrupt_v1.py\n'


def control(root):return Path(root)/'recovery_v1'
def data(path):
 v=s.read(path);return s.sealed(path) if isinstance(v,dict) and 'payload' in v and 'sha256' in v else v

def inventory(paths,root):return {p.relative_to(root).as_posix():s.sha(p) for p in sorted(paths)}


def prepare(source,root):
 source=Path(source).resolve();root=Path(root).resolve()
 if (control(root)/'manifest.json').exists():
  m=verify(root)
  if Path(m['source_root'])!=source:raise ValueError('different_source_root')
  return status(root)
 if root.exists() or root==source or source in root.parents or root in source.parents:raise ValueError('fresh_separate_recovery_root_required')
 manifest=s.sealed(source/'manifest.json');slot=source/REL;encoding=s.sealed(slot/'encoding.json');raw=s.sealed(slot/'raw.json');pause=s.sealed(source/'storage_pause.json')
 if manifest['version']!=s.RUN_VERSION or manifest['planned']!=320 or manifest['GA_config']['selection']!='uniform_random' or manifest['planning_seed']!=7:raise ValueError('source_protocol')
 if pause.get('reason')!='unsealed_evaluation_requires_review' or pause.get('automatic_resume_allowed') is not False:raise ValueError('source_pause')
 if s.sealed(source/'review.json')['review']!='PASS':raise ValueError('g0_review')
 if (slot/'summary.json').exists() or not (slot/'physical_started.json').exists() or list((slot/'evaluation').glob('0000_*/compact_000.json')) or list((slot/'evaluation').glob('0000_*/checkpoint_v2/manifest.json')):raise ValueError('not_unsealed_checkpointless_attempt')
 if any(p!=slot/'evaluation_started.json' and not p.with_name('summary.json').exists() for p in source.glob('*/generation_*/slot_*/evaluation_started.json')):raise ValueError('other_unsealed_physical_attempt')
 if any(not p.with_name('finish.json').exists() for p in source.glob('invocations/*/start.json')):raise ValueError('unknown_source_invocation')
 if raw['raw_id']!=SLOT or s.digest(encoding['candidate'])!=encoding['candidate_sha256'] or s.digest(raw['genotype'])!=encoding['genotype_sha256'] or encoding['genotype']!=raw['genotype']:raise ValueError('candidate_identity')
 if not encoding['admitted'] or data(slot/'evaluation/candidates/0000.json')!=encoding['candidate'] or s.sha(slot/'evaluation/manifest.json')!=s.sealed(slot/'evaluation_started.json')['candidate_manifest_sha256']:raise ValueError('physical_input_binding')
 receipt=s.sealed(slot/'physical_receipt.json');native_journals=list((slot/'evaluation').glob('0000_*/session_*/status.json'))
 if len(native_journals)!=1:raise ValueError('original_journal_required')
 observation=data(native_journals[0]);cost=observation['last_progress'].get('cost')
 from journal_windows_v2 import Journal
 for log in (source/'journal/progress.jsonl',native_journals[0].with_name('progress.jsonl')):
  if log.with_name('journal_pending.json').exists():raise ValueError('pending_source_journal')
  _,_,last=Journal._prefix(None,log.read_bytes())
  if last!=data(log.with_name('status.json'))['last_progress']:raise ValueError('source_journal_chain')
 # Explicit allowlist: immutable campaign inputs, CLOSED g0 metadata/packs, bound g1 inputs.
 selected=set()
 for n in ('manifest.json','readiness.json','WN10_inventory.json','catalog.json','protected.json','SDK_template.json','review.json'):
  selected.add(source/n)
 for folder in ('context','journal','invocations','storage_monitor'):
  selected.update(p for p in (source/folder).rglob('*') if p.is_file())
 g0=[]
 for method in old.METHODS:
  d=source/method/'generation_000'
  if len(list(d.glob('slot_*/summary.json')))!=4:raise ValueError('g0_not_16')
  for slot0 in sorted(d.glob('slot_*')):
   row=s.sealed(slot0/'summary.json');pack=source/'compact_storage'/slot0.relative_to(source)
   if not (pack/'commit.json').exists() or not (pack/'pruned.json').exists():raise ValueError('g0_not_compacted_pruned')
   g0.append(dict(id=row['slot_id'],summary_sha256=s.sha(slot0/'summary.json'),compact_commit_sha256=s.sha(pack/'commit.json')))
  selected.update(p for p in d.rglob('*') if p.is_file() and 'objects' not in p.relative_to(d).parts)
  for pack in (source/'compact_storage'/method/'generation_000').glob('slot_*'):
   selected.update(p for p in pack.rglob('*') if p.is_file())
 d=source/'ga/generation_001';selected.update(p for p in d.iterdir() if p.is_file())
 selected.update(slot/n for n in ('raw.json','encoding.json','encoding_started.json'))
 watched=selected|set(p for p in slot.rglob('*') if p.is_file())|{source/'storage_pause.json',source/'progress.json'}
 before=inventory(watched,source)
 if sum(p.stat().st_size for p in selected)>512*1024**2:raise ValueError('metadata_import_size_cap')
 if shutil.disk_usage(root.parent).free<8*s.GIB+sum(p.stat().st_size for p in selected):raise ValueError('preparation_disk_margin')
 root.mkdir()
 for p in sorted(selected):
  rel=p.relative_to(source);dest=s.inside(root,rel);dest.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(p,dest)
 if inventory(watched,source)!=before:raise ValueError('source_changed_during_prepare')
 c=control(root);c.mkdir();s.publish(c/'source_inventory.json',before)
 shutil.copyfile(source/'storage_pause.json',c/'source_storage_pause.json')
 attempt=dict(category='operator_interrupt',cause='KeyboardInterrupt',cause_basis='Explicit user confirmation of manual Ctrl+C',slot_id=SLOT,candidate_sha256=encoding['candidate_sha256'],genotype_sha256=encoding['genotype_sha256'],physical_wall_s=receipt['wall_s'],persisted_work=cost,work_scope='Last durable journal observation, not guaranteed final total',source_receipt_sha256=s.sha(slot/'physical_receipt.json'),source_journal_sha256=s.sha(native_journals[0].with_name('progress.jsonl')),M=None,A=None,J=None)
 s.publish(c/'original_attempt.json',attempt)
 m=dict(version=VERSION,source_root=str(source),source_manifest_sha256=s.sha(source/'manifest.json'),source_pause_sha256=s.sha(source/'storage_pause.json'),source_inventory_sha256=s.sha(c/'source_inventory.json'),imported_sha256={p.relative_to(source).as_posix():before[p.relative_to(source).as_posix()] for p in selected if p.parent!=source/'journal'},driver_sha256=s.sha(Path(__file__)),slot_id=SLOT,candidate_sha256=encoding['candidate_sha256'],genotype_sha256=encoding['genotype_sha256'],source_g0=g0,new_proposals=0,maximum_retry_calls=1,physical_budget_s=[120,600,1800],planning_seed=7,technical_fake_only=manifest['technical_fake_only'],benchmark_logical_root=str(source),planned=320,past_controller_wall_s=sum(s.sealed(p)['wall_s'] for p in source.glob('invocations/*/finish.json')),transition='Original pause retained. New metadata continuation recognizes only the confirmed operator interruption; one fresh attempt may replace its effective slot outcome.',wall='Copied completed invocation receipts already include original work. New controller invocations add retry/future work once. No renewed 120h; idle/retention/prepare/verify excluded as in original.')
 s.publish(c/'manifest.json',m);s.publish(c/'administrative_transition.json',dict(from_pause_sha256=m['source_pause_sha256'],original_attempt_sha256=s.sha(c/'original_attempt.json'),new_state='one_retry_authorized',maximum_physical_calls=1,new_proposals=0,user_authorized=True))
 (root/'CANCEL').write_bytes(FENCE)
 Journal(root/'journal').write('operator_interrupt_recovery_prepared',slot_id=SLOT,source_pause_sha256=m['source_pause_sha256'],new_proposals=0)
 verify(root);return status(root)


def verify(root):
 root=Path(root).resolve();c=control(root);m=s.sealed(c/'manifest.json');source=Path(m['source_root'])
 if m['version']!=VERSION or m['driver_sha256']!=s.sha(Path(__file__)) or m['maximum_retry_calls']!=1 or m['planned']!=320:raise ValueError('recovery_identity')
 if s.sha(c/'source_inventory.json')!=m['source_inventory_sha256']:raise ValueError('source_inventory_changed')
 for rel,h in s.sealed(c/'source_inventory.json').items():
  if s.sha(s.inside(source,rel))!=h:raise ValueError('original_source_changed:'+rel)
 for rel,h in m['imported_sha256'].items():
  if s.sha(s.inside(root,rel))!=h:raise ValueError('imported_history_changed:'+rel)
 if not (root/'journal/progress.jsonl').read_bytes().startswith((source/'journal/progress.jsonl').read_bytes()):raise ValueError('imported_journal_prefix_changed')
 if s.sha(root/'manifest.json')!=m['source_manifest_sha256'] or s.sha(source/'storage_pause.json')!=m['source_pause_sha256']:raise ValueError('original_manifest_pause_changed')
 transition=s.sealed(c/'administrative_transition.json')
 if transition['from_pause_sha256']!=m['source_pause_sha256'] or transition['original_attempt_sha256']!=s.sha(c/'original_attempt.json') or transition['maximum_physical_calls']!=1 or transition['new_proposals']!=0:raise ValueError('administrative_transition_changed')
 enc=s.sealed(root/REL/'encoding.json');raw=s.sealed(root/REL/'raw.json')
 if s.digest(enc['candidate'])!=m['candidate_sha256'] or s.digest(enc['genotype'])!=m['genotype_sha256'] or raw['genotype']!=enc['genotype']:raise ValueError('retry_input_changed')
 for item in m['source_g0']:
  method,g,i=item['id'].replace('/g','/').replace('/s','/').split('/');d=old.directory(root,method,int(g),int(i))
  if s.sha(d/'summary.json')!=item['summary_sha256'] or s.sha(root/'compact_storage'/d.relative_to(root)/'commit.json')!=item['compact_commit_sha256']:raise ValueError('g0_changed')
 campaign.verify(root);return m


def status(root):
 root=Path(root).resolve();m=s.sealed(control(root)/'manifest.json');state=campaign.status(root);row=root/REL/'summary.json';reserved=(control(root)/'retry_reserved.json').exists()
 if row.exists():category=s.sealed(row)['category'];phase='retry_complete' if category!='infrastructure_error' else 'retry_infrastructure_error_requires_review'
 else:phase='retry_uncertain_or_pending_requires_review' if reserved else 'retry_authorized_not_started'
 original=s.sealed(control(root)/'original_attempt.json');state['recovery']=dict(version=VERSION,state=phase,logical_slot=SLOT,new_proposals=0,original_attempt=original,retry_physical_calls=int((root/REL/'physical_started.json').exists()),logical_benchmark_planned=320,source_root=m['source_root'],source_pause_preserved=True)
 state['methods']['ga']['physical_attempts_including_interrupt']=state['methods']['ga']['physical_entries']+1
 state['methods']['ga']['native_wall_s_including_interrupt']=state['methods']['ga']['native_wall_s']+original['physical_wall_s']
 state['recovery']['retry_native_wall_s']=s.sealed(root/REL/'physical_receipt.json')['wall_s'] if (root/REL/'physical_receipt.json').exists() else None
 return state


class RetrySealed(BaseException):pass


@contextlib.contextmanager
def execution(root,*,only_retry=False,fault=None):
 root=Path(root).resolve();base_put=campaign.api._BASE_PUT;base_seal=old.seal_slot
 def put(path,value):
  if Path(path)==root/REL/'summary.json':
   original=s.sealed(control(root)/'original_attempt.json')
   value=dict(value,original_attempt_wall_s=original['physical_wall_s'],original_persisted_work=original['persisted_work'],original_work_scope=original['work_scope'],retry_native_wall_s=value.get('native_wall_s'),total_known_native_wall_s=original['physical_wall_s']+(value.get('native_wall_s') or 0),infrastructure_retry=True,original_attempt_category='operator_interrupt',original_attempt_reference=str(control(root)/'original_attempt.json'),algorithmic_proposal_consumed_once=True,physical_attempt_number=1)
  return base_put(path,value)
 def seal(*a,**kw):
  if only_retry:
   if a[1:4]!=('ga',1,0):raise ValueError('retry_scope')
   if fault:fault('before_retry_seal')
  row=base_seal(*a,**kw)
  if only_retry:raise RetrySealed()
  return row
 fence=root/'CANCEL'
 if not fence.exists() or fence.read_bytes()!=FENCE:raise ValueError('recovery_controller_fence_required')
 fence.unlink() # Own NEW control flag only. Original root/pause never touched.
 try:
  with patch.object(campaign.api,'_BASE_PUT',put),patch.object(old,'seal_slot',seal):yield
 finally:
  if not fence.exists():fence.write_bytes(FENCE)


def durable(root):
 slot=Path(root)/REL;child=slot/'evaluation'
 if not (child/'state.json').exists():return False
 state=data(child/'state.json');paths=list(child.glob('0000_*/compact_000.json'))
 if state.get('active') is not None or not state.get('finished') or len(paths)!=1 or not data(child/'results.json').get('rows'):return False
 if s.sealed(paths[0])['metadata']['input_candidate_sha256']!=s.sealed(control(root)/'manifest.json')['candidate_sha256']:raise ValueError('durable_retry_candidate')
 return True


def finalize(root):
 root=Path(root).resolve();row=root/REL/'summary.json'
 if not row.exists():return status(root)
 value=s.sealed(row)
 if value['candidate_sha256']!=s.sealed(control(root)/'manifest.json')['candidate_sha256']:raise ValueError('result_candidate_changed')
 s.publish(control(root)/'retry_done.json',dict(summary_sha256=s.sha(row),category=value['category'],new_proposals=0,physical_attempts=2))
 if value['category']!='infrastructure_error':
  with old.api.lock(root):campaign.maintain(root)
 return status(root)


def retry(root,*,execute=False,technical=False,evaluate=None,free=None,fault=None):
 root=Path(root).resolve();m=verify(root)
 if not execute or technical!=m['technical_fake_only'] or (not technical and evaluate is not None):raise ValueError('explicit_retry_mode')
 if (root/REL/'summary.json').exists():return finalize(root)
 reservation=control(root)/'retry_reserved.json'
 if reservation.exists():
  if not durable(root) or any(not p.with_name('finish.json').exists() for p in root.glob('invocations/*/start.json')):return status(root)
  with old.api.lock(root),campaign.identity(),campaign.compact_access(root),campaign.api.scope():
   inv=root/'invocations'/('recovered_seal_'+str(time.time_ns()));s.publish(inv/'start.json',dict(method='ga',started_unix_s=time.time()));tick=time.perf_counter()
   try:
    result=old.extract_physical(root/REL,root/REL/'evaluation',True)
    with execution(root,only_retry=True):
     try:old.seal_slot(root,'ga',1,0,s.sealed(root/REL/'encoding.json'),result,time.perf_counter())
     except RetrySealed:pass
   finally:s.publish(inv/'finish.json',dict(wall_s=time.perf_counter()-tick))
  return finalize(root)
 if status(root)['wall_s']>=s.sealed(root/'manifest.json')['wall_limit_s']:return status(root)
 s.Guard(root,campaign.policy(root),free=free).check('batch')
 s.publish(reservation,dict(slot_id=SLOT,candidate_sha256=m['candidate_sha256'],maximum_new_calls=1,started_unix_s=time.time()))
 if fault:fault('after_retry_reservation')
 try:
  with execution(root,only_retry=True,fault=fault):campaign.resume(root,'ga',through=1,execute=True,technical=technical,evaluate=evaluate,free=free)
 except RetrySealed:pass
 return finalize(root)


def resume(root,method,*,through=19,execute=False,technical=False,**kw):
 root=Path(root).resolve();m=verify(root)
 if not execute or technical!=m['technical_fake_only']:raise ValueError('explicit_continuation_mode')
 if status(root)['recovery']['state']!='retry_complete':return status(root)
 with execution(root):campaign.resume(root,method,through=through,execute=True,technical=technical,**kw)
 return status(root)


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','retry','resume'));p.add_argument('--source',type=Path);p.add_argument('--root',required=True,type=Path);p.add_argument('--slot',default=SLOT,choices=(SLOT,));p.add_argument('--method',choices=old.METHODS);p.add_argument('--through',type=int,default=19);p.add_argument('--execute',action='store_true');a=p.parse_args()
 with old.physical.source.previous.prior.previous.frozen.integrity_cache():
  if a.mode=='prepare':
   if a.source is None:p.error('--source required')
   result=prepare(a.source,a.root)
  elif a.mode=='retry':result=retry(a.root,execute=a.execute)
  elif a.mode=='resume':result=resume(a.root,a.method,through=a.through,execute=a.execute)
  else:verify(a.root);result=status(a.root)
 print(json.dumps(result,indent=2))
if __name__=='__main__':main()
