"""One extraordinary Base g2 API session; same logical 320-slot WF20 benchmark."""
import argparse,contextlib,json,shutil,sys,time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import recover_wf20_operator_interrupt_v1 as prior
import wf20_extra_API_session_transport_v1 as transport
s=prior.s;campaign=prior.campaign;api=campaign.api;old=prior.old
VERSION='WF20_API_exhaustion_recovery_v1';TARGET=Path('base/generation_002')
FENCE=b'WF20 API recovery controller required; use recover_wf20_API_exhaustion_v1.py\n'


def control(root):return Path(root)/'api_recovery_v1'


@contextlib.contextmanager
def scope():
 with patch.multiple(api,blocked_batch=transport.blocked_batch,verify_inner=transport.verify_inner,receive=transport.receive),patch.object(prior,'FENCE',FENCE):yield


def validate_sessions(root):
 d=Path(root)/TARGET;ss=sorted((d/'api_sessions').glob('session_*'))
 if len(ss)!=3 or (d/'api.json').exists() or (d/'reserved.json').exists() or list(d.glob('slot_*')):raise ValueError('three_closed_503_sessions_with_zero_proposals_required')
 records=[]
 from journal_windows_v2 import Journal
 for sd in ss:
  receipts=sorted(sd.glob('attempt_*_receipt.json'));intents=list(sd.glob('attempt_*_intent.json'));errors=list(sd.glob('attempt_*_error.json'));http=list(sd.glob('http_*.json'))
  if len(receipts)!=6 or len(intents)!=6 or len(errors)!=6 or len(http)!=6 or list(sd.glob('attempt_*_response.json')) or s.sealed(sd/'finish.json')['outcome']!='paused_api':raise ValueError('not_confirmed_503_only')
  if (sd/'journal_pending.json').exists():raise ValueError('pending_API_journal')
  _,_,last=Journal._prefix(None,(sd/'progress.jsonl').read_bytes())
  if last!=prior.data(sd/'status.json')['last_progress']:raise ValueError('API_journal_chain')
  for p in receipts:
   r=s.sealed(p)
   if r['status_code']!=503 or r['error']['status_code']!=503:raise ValueError('non503_or_uncertain_attempt')
   for n,h in r['artifacts'].items():
    if s.sha(sd/n)!=h:raise ValueError('attempt_artifact_changed')
  if any(prior.data(p).get('status_code')!=503 for p in http) or any(prior.data(p).get('error',{}).get('status_code')!=503 for p in errors):raise ValueError('contradictory_HTTP_error_evidence')
  records.append(dict(session=sd.name,attempts=6,HTTP_statuses=[503]*6,wall_s=s.sealed(sd/'finish.json')['wall_s'],finish_sha256=s.sha(sd/'finish.json')))
 return records


def prepare(source,root):
 source=Path(source).resolve();root=Path(root).resolve()
 if (control(root)/'manifest.json').exists():
  m=verify(root)
  if Path(m['source_root'])!=source:raise ValueError('different_source')
  return status(root)
 if root.exists() or root==source or source in root.parents or root in source.parents:raise ValueError('fresh_separate_root_required')
 prior.verify(source);state=prior.status(source);sessions=validate_sessions(source)
 if state['recovery']['state']!='retry_complete' or state['storage_pause'] or state['halt'] or state['unknown_invocations']:raise ValueError('source_not_closed_and_reconciled')
 if any(not p.with_name('summary.json').exists() for p in source.glob('*/generation_*/slot_*/physical_started.json')):raise ValueError('open_evaluation')
 if list(source.rglob('journal_pending.json')):raise ValueError('pending_source_journal')
 # Already-pruned metadata and materialized compact evidence only, never object payloads.
 paths=[p for p in source.rglob('*') if p.is_file() and 'objects' not in p.relative_to(source).parts]
 size=sum(p.stat().st_size for p in paths)
 if size>512*1024**2 or shutil.disk_usage(root.parent).free<8*s.GIB+size:raise ValueError('metadata_import_cap_or_disk_margin')
 inventory=prior.inventory(paths,source);root.mkdir()
 for p in paths:
  dest=s.inside(root,p.relative_to(source));dest.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(p,dest)
 if prior.inventory(paths,source)!=inventory:raise ValueError('source_changed_during_prepare')
 c=control(root);s.publish(c/'source_inventory.json',inventory)
 mutable={'CANCEL','progress.json','journal/progress.jsonl','journal/status.json'}
 m=dict(version=VERSION,source_root=str(source),source_manifest_sha256=s.sha(source/'manifest.json'),driver_sha256=s.sha(Path(__file__)),transport_sha256=s.sha(Path(transport.__file__)),source_inventory_sha256=s.sha(c/'source_inventory.json'),imported_sha256={n:h for n,h in inventory.items() if n not in mutable},target='base/g2',original_sessions=sessions,original_session_wall_s=sum(x['wall_s'] for x in sessions),original_attempts=18,extra_sessions=1,maximum_target_sessions=4,maximum_target_HTTP_attempts=24,new_proposals=0,planned=320,technical_fake_only=s.sealed(source/'manifest.json')['technical_fake_only'],past_controller_wall_s=state['wall_s'],wall_limit_s=432000,exception='One extra session, up to six confirmed503-only sends. API budget extends by one session/six sends for Base g2 only. Other batch limits unchanged. No reset of aggregate wall, no extra logical request or proposal.')
 s.publish(c/'manifest.json',m);(root/'CANCEL').write_bytes(FENCE)
 from journal_windows_v2 import Journal
 Journal(root/'journal').write('extra_API_session_authorized',target='base/g2',source_manifest_sha256=m['source_manifest_sha256'],maximum_extra_sessions=1,new_proposals=0)
 verify(root);return status(root)


def verify(root):
 root=Path(root).resolve();m=s.sealed(control(root)/'manifest.json')
 if m['version']!=VERSION or m['driver_sha256']!=s.sha(Path(__file__)) or m['transport_sha256']!=s.sha(Path(transport.__file__)) or m['extra_sessions']!=1:raise ValueError('recovery_code_or_authorization_changed')
 inv=control(root)/'source_inventory.json'
 if s.sha(inv)!=m['source_inventory_sha256']:raise ValueError('source_inventory_changed')
 source=Path(m['source_root'])
 for n,h in s.sealed(inv).items():
  if s.sha(s.inside(source,n))!=h:raise ValueError('source_changed:'+n)
 for n,h in m['imported_sha256'].items():
  if s.sha(s.inside(root,n))!=h:raise ValueError('imported_history_changed:'+n)
 if s.sha(root/'manifest.json')!=m['source_manifest_sha256']:raise ValueError('scientific_manifest_changed')
 if not (root/'journal/progress.jsonl').read_bytes().startswith((source/'journal/progress.jsonl').read_bytes()):raise ValueError('journal_history_changed')
 with scope():prior.verify(root)
 return m


def status(root):
 root=Path(root).resolve();m=s.sealed(control(root)/'manifest.json')
 with scope():v=prior.status(root)
 d=root/TARGET/'api_sessions/session_003';f=d/'finish.json'
 v['API_recovery']=dict(version=VERSION,target='base/g2',original_sessions=3,original_attempts=18,original_session_wall_s=m['original_session_wall_s'],extra_sessions_opened=int(d.exists()),extra_attempts=len(list(d.glob('attempt_*_intent.json'))),extra_session_wall_s=s.sealed(f)['wall_s'] if f.exists() else None,extra_outcome=s.sealed(f)['outcome'] if f.exists() else None,extra_state=s.sealed(f)['outcome'] if f.exists() else 'response_received_pending_processing' if list(d.glob('attempt_*_response.json')) else 'open_or_uncertain_session_requires_review' if d.exists() else 'not_started',maximum_extra_sessions=1,proposal_budget_unchanged=320,past_controller_wall_s=m['past_controller_wall_s'],wall_note='Original finished invocations copied once; new invocation wall added once; no renewed 120 hours.')
 return v


def resume(root,method,*,through=2,execute=False,technical=False,**kw):
 root=Path(root).resolve();m=verify(root)
 if not execute or technical!=m['technical_fake_only']:raise ValueError('explicit_mode_required')
 with scope():prior.resume(root,method,through=through,execute=True,technical=technical,**kw)
 return status(root)


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','resume'));p.add_argument('--source',type=Path);p.add_argument('--root',type=Path,required=True);p.add_argument('--method',choices=old.METHODS);p.add_argument('--through',type=int,default=2);p.add_argument('--execute',action='store_true');a=p.parse_args()
 with old.physical.source.previous.prior.previous.frozen.integrity_cache():
  if a.mode=='prepare':
   if a.source is None:p.error('--source required')
   v=prepare(a.source,a.root)
  elif a.mode=='resume':v=resume(a.root,a.method,through=a.through,execute=a.execute)
  else:verify(a.root);v=status(a.root)
 print(json.dumps(v,indent=2))
if __name__=='__main__':main()
