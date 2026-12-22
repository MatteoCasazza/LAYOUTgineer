"""Only synthetic, kilobyte-scale payloads in pytest temporary directories."""
import copy,json,os,sys
from pathlib import Path
from unittest.mock import patch
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
from thesis.experiments import wf20_compact_schema_v1 as s
from thesis.experiments import wf20_compact_retention_v1 as r
from thesis.experiments.wf20_compact_verify_v1 import verify_pack


def synthetic(tmp_path,complete=True):
 root=tmp_path/'run';root.mkdir();s.publish(root/'manifest.json',dict(version=s.RUN_VERSION,code_sha256={},storage={}))
 slot=root/'base/generation_000/slot_000';slot.mkdir(parents=True)
 candidate={'layout':{'synthetic_only':True},'allocation':{'P1':'Fanuc'}};genotype={'genes':[.5]*21,'order_id':'synthetic'}
 s.publish(slot/'encoding.json',dict(candidate=candidate,candidate_sha256=s.digest(candidate),genotype=genotype,genotype_sha256=s.digest(genotype)))
 child=slot/'evaluation';child.mkdir();(child/'state.json').write_text(json.dumps(dict(active=None,finished=True)))
 native=child/'0000_synthetic/compact_000.json';native.parent.mkdir()
 s.publish(slot/'physical_started.json',dict(synthetic=True))
 robots={n:dict(joints_rad=[0]*6,holding=None,tool_closed=False) for n in ('UR5e','Fanuc')}
 state=dict(time_s=10.,robots=robots,inventory={f'P{i}':'installed_goal' for i in range(8)})
 actions=[dict(id=f'P{i}',task=f'P{i}',kind='task',status='pass',duration_s=1.) for i in range(1,8)]
 header=dict(state=state,completed_action_ids=[a['id'] for a in actions],next_action_index=7,evidence=[])
 arrays={k:[] for k in s.KEEP_FIELDS};arrays.update(actions=actions,inventory_transitions=[{'task':f'P{i}'} for i in range(1,8)],terminal_PLACE_witnesses=[dict(status='synthetic_witness',depth=0)],release_contact_audits=[dict(status='synthetic_exact_release')])
 def compact(path,metadata,checkpoint=None):
  fields={}
  for key,rows in arrays.items():
   obj=dict(field=key,offset=0,rows=rows);raw=s.encode(obj);h=s.digest(obj);p=path.parent/'objects'/(h+'.json');p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(raw)
   fields[key]=dict(total_count=len(rows),prefix_count=0,tail=[dict(sha256=h,bytes=len(raw))])
  value=dict(metadata=metadata,fields=fields)
  if checkpoint:value['checkpoint']=dict(envelope=dict(payload=checkpoint,sha256=s.digest(checkpoint)),objects='checkpoint_v2/objects')
  s.publish(path,value)
 replay=native.parent/'continuous_replay/compact.json';replay.parent.mkdir();compact(replay,{})
 meta=dict(evaluation_status='pass' if complete else 'inconclusive',simulation_complete=complete,validation_complete=complete,continuous_replay=dict(status='pass',scene_count=1,initial_state_calls=1,search_calls=0,IK_calls=0,state=state,compact_sha256=s.sha(replay)),input_candidate=candidate,input_candidate_sha256=s.digest(candidate),initial_state=dict(robots=robots),candidate=dict(schedule=dict(actions=actions)),M=10.,A=1.,J=.5*10/s.M0+.5/s.A0)
 compact(native,meta,header)
 row=dict(slot_id='base/g0/s0',method='base',generation=0,index=0,candidate_sha256=s.digest(candidate),complete=complete,continuous_replay_PASS=complete,category='complete' if complete else 'search_inconclusive',M=meta['M'] if complete else None,A=meta['A'] if complete else None,J=meta['J'] if complete else None,artifacts={p.relative_to(slot).as_posix():s.sha(p) for p in slot.rglob('*') if p.is_file()})
 s.publish(slot/'summary.json',row)
 from journal_windows_v2 import Journal
 (root/'journal').mkdir()
 Journal(root/'journal').write('slot_sealed',method='base',generation=0,index=0,summary_sha256=s.sha(slot/'summary.json'))
 proof=dict(parking_count=0,handoff_count=0,parking_duration_simulated_s=0,actions=[],provenance={}) if complete else None
 return root,slot,proof


@pytest.mark.parametrize('complete',[True,False])
def test_build_prune_read_no_heavy_objects_and_idempotent(tmp_path,complete):
 root,slot,proof=synthetic(tmp_path,complete);record=r.build(root,slot,proof=proof);before=sum(p.stat().st_size for p in slot.rglob('*') if p.is_file())
 r.prune(root,slot,enabled=True);assert not list(slot.rglob('objects/*.json'))
 assert r.prune(root,slot,enabled=True)==r.prune(root,slot,enabled=True)
 assert verify_pack(root,slot)[0]==record
 assert sum(p.stat().st_size for p in slot.rglob('*') if p.is_file())<before
 assert r.build(root,slot,proof=proof)==record
 assert record['row']['J'] is not None if complete else record['row']['J'] is None


@pytest.mark.parametrize('stage',['before_commit','after_commit','before_unlink','after_unlink','after_pruned'])
def test_crash_transaction_recovery(tmp_path,stage):
 root,slot,proof=synthetic(tmp_path)
 def crash(event):
  if stage==event:raise RuntimeError('injected')
 with pytest.raises(RuntimeError):
  r.build(root,slot,proof=proof,fault=crash)
  r.prune(root,slot,enabled=True,fault=crash)
 r.build(root,slot,proof=proof);r.prune(root,slot,enabled=True);verify_pack(root,slot)


@pytest.mark.parametrize('kind',['open','pending','uncertain','corrupt','missing','missing_witness','wrong_proof'])
def test_fail_closed_no_deletion(tmp_path,kind):
 root,slot,proof=synthetic(tmp_path)
 before=list(slot.rglob('objects/*.json'))
 if kind=='open':(slot/'evaluation/state.json').write_text(json.dumps(dict(active=0,finished=False)))
 if kind=='pending':(root/'journal_pending.json').write_text('{}')
 if kind=='uncertain':s.publish(root/'invocations/uncertain/start.json',{})
 if kind=='corrupt':before[0].write_text('{}')
 if kind=='missing':before[0].unlink() # deliberate fixture corruption only
 if kind=='missing_witness':
  native=next(slot.glob('evaluation/0000_*/compact_000.json'));v=s.sealed(native);v['fields']['terminal_PLACE_witnesses']['total_count']=0
  # Updating fixture seals cannot hide an inconsistent required witness count.
  native.write_bytes(s.encode(dict(payload=v,sha256=s.digest(v))));row=s.sealed(slot/'summary.json');row['artifacts'][native.relative_to(slot).as_posix()]=s.sha(native);(slot/'summary.json').write_bytes(s.encode(dict(payload=row,sha256=s.digest(row))))
 if kind=='wrong_proof':proof['parking_count']=1
 with pytest.raises((ValueError,FileNotFoundError)):r.build(root,slot,proof=proof)
 assert not (root/'compact_storage/base/generation_000/slot_000/commit.json').exists()
 assert all(p.exists() for p in before if kind!='missing' or p!=before[0])


def test_hardlinks_external_alias_not_reclaimed(tmp_path):
 root,slot,proof=synthetic(tmp_path);obj=next(slot.rglob('objects/*.json'));alias=tmp_path/'preserved_external_link';os.link(obj,alias);h=s.sha(alias)
 r.build(root,slot,proof=proof);r.prune(root,slot,enabled=True)
 assert alias.exists() and s.sha(alias)==h and alias.stat().st_nlink==1


def test_missing_object_without_intent_blocked(tmp_path):
 root,slot,proof=synthetic(tmp_path);r.build(root,slot,proof=proof);next(slot.rglob('objects/*.json')).unlink()
 with pytest.raises(ValueError,match='uncommitted_object_loss'):verify_pack(root,slot)


def test_historical_root_forbidden(tmp_path):
 root,slot,proof=synthetic(tmp_path);p=root/'manifest.json';v=s.sealed(p);v['version']='historical';p.write_bytes(s.encode(dict(payload=v,sha256=s.digest(v))))
 with pytest.raises(ValueError,match='historical_root'):r.build(root,slot,proof=proof)


def test_disk_guard_threshold_semantics():
 cfg=s.Policy();g=s.Guard(Path('.'),cfg,free=lambda p:24*s.GIB)
 for op in ('API','batch','evaluation'):assert g.check(op)['pass_check']
 for op,free in [('API',24*s.GIB-1),('evaluation',12*s.GIB-1),('volumetric_write',8*s.GIB-1)]:
  with pytest.raises(s.StoragePause):s.Guard(Path('.'),cfg,free=lambda p:free).check(op)
 with pytest.raises(ValueError):s.Policy(batch_bytes=23*s.GIB)


def test_compact_cap_and_explicit_enable(tmp_path):
 root,slot,proof=synthetic(tmp_path)
 with pytest.raises(ValueError,match='size_cap'):r.build(root,slot,proof=proof,policy=s.Policy(max_compact_bytes=100))
 r.build(root,slot,proof=proof)
 with pytest.raises(ValueError,match='explicit_pruning'):r.prune(root,slot)


def test_symlink_and_escape_rejected(tmp_path):
 with pytest.raises(ValueError):s.inside(tmp_path,'../outside')


def test_witness_tamper_after_commit(tmp_path):
 root,slot,proof=synthetic(tmp_path);r.build(root,slot,proof=proof)
 pack=root/'compact_storage'/slot.relative_to(root);p=pack/'record.json';v=s.sealed(p);v['evidence']['terminal_PLACE_witnesses']=[];p.write_bytes(s.encode(dict(payload=v,sha256=s.digest(v))))
 with pytest.raises(ValueError,match='compact_commit'):r.prune(root,slot,enabled=True)
 assert list(slot.rglob('objects/*.json'))


@pytest.fixture(scope='module')
def prepared(tmp_path_factory):
 import world_campaign_20x4_compact_storage_v1 as runner
 from google import genai
 root=tmp_path_factory.mktemp('compact_runner')/'new'
 def no(*a,**k):raise AssertionError('real API or physics forbidden')
 with patch.object(genai,'Client',no),runner.api.previous.smoke.no_physics(),runner.old.physical.source.previous.prior.previous.frozen.integrity_cache():runner.prepare(root,technical=True,enable_pruning=True)
 return root

@pytest.fixture
def campaign(prepared,tmp_path):
 # Tiny temporary fake roots only: mutable journals must never share hardlinks.
 root=tmp_path/'campaign';root.mkdir()
 for p in prepared.rglob('*'):
  q=root/p.relative_to(prepared)
  if p.is_dir():q.mkdir(exist_ok=True)
  else:
   import shutil
   q.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(p,q)
 return root

@pytest.fixture
def fake_methods(monkeypatch):
 import world_campaign_20x4_compact_storage_v1 as runner
 from google import genai
 def no(*a,**k):pytest.fail('real API/physics forbidden')
 monkeypatch.setattr(genai,'Client',no)
 def process(raw,i,method,best):
  runner.old.model.strict.parse(raw,i,best);g={k:raw[k] for k in ('version','genes','order_id')}
  return dict(admitted=False,category='empty_free_region',candidate=None,candidate_sha256=None,genotype=g,genotype_sha256=s.digest(g))
 monkeypatch.setattr(runner.old.model.strict,'process',process)
 monkeypatch.setattr(runner.old.model.strict.common.decoder,'decode',lambda *a,**k:dict(admitted=False,category='empty_free_region',candidate=None,candidate_sha256=None,failure='synthetic'))
 with runner.api.previous.smoke.no_physics(),runner.old.physical.source.previous.prior.previous.frozen.integrity_cache():yield runner


def test_runner_all_four_methods_guard_compaction_review_analysis(campaign,fake_methods,tmp_path):
 runner=fake_methods
 from test_world_campaign_20x4_API_v1 import Client,initial,Clock
 for method in runner.old.METHODS:
  clock=Clock();runner.resume(campaign,method,execute=True,technical=True,client=Client([initial()]) if method in ('base','rcp') else None,clock=clock,sleep_fn=clock.sleep,free=lambda p:100*s.GIB)
 assert runner.review(campaign)['review']=='PASS'
 state=runner.status(campaign);assert state['consumed']==state['sealed']==state['compacted_slots']==state['pruned_slots']==16
 assert runner.verify(campaign)['GA_config']['selection']=='uniform_random'
 from world_campaign_20x4_compact_artifacts_v1 import collect,export
 m,rows,curves,summary=collect(campaign);assert len(rows)==16 and len(curves)==80
 export(campaign,tmp_path/'analysis',plots=True);assert len(list((tmp_path/'analysis').glob('*.png')))==2
 before={p:s.sha(p) for p in campaign.glob('*/generation_000/slot_*/summary.json')}
 runner.resume(campaign,'ga',execute=True,technical=True,free=lambda p:100*s.GIB)
 assert all(s.sha(p)==h for p,h in before.items())
 # Exactly one new generation per invocation, even through=19.
 runner.resume(campaign,'ga',through=19,execute=True,technical=True,free=lambda p:100*s.GIB)
 assert len(runner.old.rows(campaign,'ga'))==8


def test_runner_low_disk_before_api_leaves_zero_slots(campaign,fake_methods):
 runner=fake_methods
 from test_world_campaign_20x4_API_v1 import Client
 c=Client([]);state=runner.resume(campaign,'base',execute=True,technical=True,client=c,free=lambda p:0)
 assert not c.calls and state['consumed']==state['sealed']==0 and state['storage_pause']['automatic_resume_allowed']
 state=runner.resume(campaign,'base',execute=True,technical=True,client=c,free=lambda p:1)
 assert state['sealed']==0 and len(list((campaign/'storage_pauses').iterdir()))==2


def test_runner_503_pause_and_resume_never_changes_slots(campaign,fake_methods):
 runner=fake_methods
 from test_world_campaign_20x4_API_v1 import Client,initial,Clock,fail
 clock=Clock();c=Client([fail(503) for _ in range(6)])
 state=runner.resume(campaign,'base',execute=True,technical=True,client=c,clock=clock,sleep_fn=clock.sleep,free=lambda p:100*s.GIB)
 assert len(c.calls)==6 and state['consumed']==state['sealed']==0
 assert state['API_state']['state']=='paused_api'
 other=Client([]);runner.resume(campaign,'rcp',execute=True,technical=True,client=other,free=lambda p:100*s.GIB)
 assert not other.calls and runner.status(campaign)['sealed']==0
 runner.resume(campaign,'base',execute=True,technical=True,client=Client([initial()]),clock=clock,sleep_fn=clock.sleep,free=lambda p:100*s.GIB)
 assert runner.status(campaign)['sealed']==4


def test_runner_blocks_unsealed_physical_without_repeat(campaign,fake_methods):
 runner=fake_methods;out=runner.old.directory(campaign,'ga',0,0);s.publish(out/'evaluation_started.json',dict(synthetic=True))
 state=runner.resume(campaign,'ga',execute=True,technical=True,free=lambda p:100*s.GIB)
 assert state['sealed']==0 and not state['storage_pause']['automatic_resume_allowed']
 assert runner.resume(campaign,'ga',execute=True,technical=True,free=lambda p:100*s.GIB)['sealed']==0


def test_runner_crash_after_raw_api_no_resend(campaign,fake_methods):
 runner=fake_methods
 from test_world_campaign_20x4_API_v1 import Client,initial,Clock
 clock=Clock();client=Client([initial()])
 def injected(stage):raise RuntimeError('injected after saved response')
 with pytest.raises(RuntimeError):runner.resume(campaign,'base',execute=True,technical=True,client=client,clock=clock,sleep_fn=clock.sleep,api_fault=injected,free=lambda p:100*s.GIB)
 runner.resume(campaign,'base',execute=True,technical=True,client=Client([]),clock=clock,sleep_fn=clock.sleep,free=lambda p:100*s.GIB)
 assert len(client.calls)==1 and runner.status(campaign)['sealed']==4


def test_guard_before_fake_evaluator_and_mid_call_not_retried(campaign,fake_methods,monkeypatch):
 runner=fake_methods;calls=[]
 def decoded(*a,**k):return dict(admitted=True,category='preflight_admitted_not_evaluated',candidate={'layout':{}},candidate_sha256=s.digest({'layout':{}}))
 monkeypatch.setattr(runner.old.model.strict.common.decoder,'decode',decoded)
 def fake_physical(root,method,g,i,candidate,evaluate=None):
  out=runner.old.directory(root,method,g,i);s.publish(out/'evaluation_started.json',dict(synthetic=True))
  calls.append(i)
  raise s.StoragePause(dict(operation='volumetric_write',synthetic=True))
 monkeypatch.setattr(runner.old,'physical_once',fake_physical)
 state=runner.resume(campaign,'random',execute=True,technical=True,free=lambda p:100*s.GIB)
 assert calls==[0] and state['sealed']==0 and not state['storage_pause']['automatic_resume_allowed']
 runner.resume(campaign,'random',execute=True,technical=True,free=lambda p:100*s.GIB)
 assert calls==[0]


def test_previous_WF20_qualification_hashes_unchanged():
 for name in ('WF20_offline_validation_v1.json','WF20_GA_selection_validation_v2.json'):
  v=s.read(ROOT/'docs/case2'/name)
  assert all(s.sha(ROOT/p)==h for p,h in v['files_sha256'].items())


def test_guard_evaluation_denial_does_not_call_fake_or_seal_failure(campaign,fake_methods,monkeypatch):
 runner=fake_methods;calls=[];checks=[]
 def decoded(*a,**k):return dict(admitted=True,category='preflight_admitted_not_evaluated',candidate={'layout':{}},candidate_sha256=s.digest({'layout':{}}))
 monkeypatch.setattr(runner.old.model.strict.common.decoder,'decode',decoded)
 monkeypatch.setattr(runner.old,'physical_once',lambda *a,**k:calls.append(a))
 def free(p):
  checks.append(p);return 100*s.GIB if len(checks)==1 else 11*s.GIB
 state=runner.resume(campaign,'random',execute=True,technical=True,free=free)
 assert not calls and state['sealed']==0 and state['storage_pause']['automatic_resume_allowed']
 assert state['storage_pause']['phase']=='before_evaluation' and state['methods']['random']['physical_entries']==0


def test_independent_semantics_missing_materialized_witness(tmp_path):
 from thesis.experiments.wf20_compact_verify_v1 import verify_record
 root,slot,proof=synthetic(tmp_path);v=r.build(root,slot,proof=proof)
 v['evidence']['terminal_PLACE_witnesses']=[];v['evidence_counts']['terminal_PLACE_witnesses']=0
 with pytest.raises(ValueError,match='missing_witness'):verify_record(v)


def test_complete_compact_analysis_after_unlink(tmp_path,monkeypatch):
 import world_campaign_20x4_compact_artifacts_v1 as artifacts
 root,slot,proof=synthetic(tmp_path);record=r.build(root,slot,proof=proof);r.prune(root,slot,enabled=True);row=record['row']
 # Exercise the compact proof adapter and real CSV/plot exporter, with no remaining source objects.
 def consolidated(path):
  assert artifacts.prior.complete_proof(slot,row)['compact_proof']
  curves=[dict(method=m,iteration=1,best_cumulative_J=row['J'] if m=='base' else None) for m in artifacts.prior.METHODS]
  summary=[dict(method=m,complete=1 if m=='base' else 0,complete_rate_planned=1/80 if m=='base' else 0) for m in artifacts.prior.METHODS]
  return dict(GA=dict(label='GA Random Selection')), [row], curves, summary
 monkeypatch.setattr(artifacts,'_BASE_COLLECT',consolidated)
 artifacts.export(root,tmp_path/'complete_analysis')
 assert str(row['J']) in (tmp_path/'complete_analysis/iterations.csv').read_text()
 assert len(list((tmp_path/'complete_analysis').glob('*.png')))==2
 assert s.read(tmp_path/'complete_analysis/provenance.json')['version'].startswith(s.VERSION)


def test_resume_finishes_maintenance_even_if_requested_generation_closed(campaign,fake_methods,monkeypatch):
 runner=fake_methods
 runner.resume(campaign,'random',execute=True,technical=True,free=lambda p:100*s.GIB)
 calls=[];original=runner.maintain
 def counted(*a,**k):calls.append(True);return original(*a,**k)
 monkeypatch.setattr(runner,'maintain',counted)
 state=runner.resume(campaign,'random',execute=True,technical=True,free=lambda p:100*s.GIB)
 assert calls and state['sealed']==4
