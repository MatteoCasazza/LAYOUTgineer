"""Offline synthetic maintenance qualification; no API, evaluator or simulation."""
import ast,contextlib,copy,dataclasses,hashlib,inspect,json,os,sys
from pathlib import Path
from unittest.mock import patch
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
from thesis.experiments import wf20_maintenance_optimized_v1 as fast
from thesis.experiments import wf20_compact_retention_v2 as old
from thesis.experiments import wf20_compact_schema_v2 as s
from test_wf20_compact_projection_v2 import fixture,replace


@pytest.fixture(autouse=True)
def offline_only(monkeypatch):
 from google import genai
 import world_campaign_20x4_compact_storage_v2 as campaign
 def forbidden(*a,**k):raise AssertionError('real API/physics forbidden')
 monkeypatch.setattr(genai,'Client',forbidden)
 with campaign.api.previous.smoke.no_physics():yield


def inventory(root):return {p.relative_to(root).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in root.rglob('*') if p.is_file()}


def prepared(tmp_path,complete=True):
 root,slot,proof,*_=fixture(tmp_path,complete)
 m=s.sealed(root/'manifest.json');m['storage']=dict(pruning_enabled=True,policy=dataclasses.asdict(s.Policy()));replace(root/'manifest.json',m)
 return root,slot,proof


@contextlib.contextmanager
def isolated_campaign(root,proof):
 import world_campaign_20x4_compact_storage_v2 as campaign
 def verify(r):
  for p in Path(r).glob('compact_storage/*/generation_*/slot_*/commit.json'):
   old.verify_pack(r,Path(r)/p.parent.relative_to(Path(r)/'compact_storage'))
  return s.sealed(Path(r)/'manifest.json')
 # The fixture isolates the maintenance worker from unrelated scientific
 # campaign setup. Original full pack/journal/receipt checks remain real.
 with patch.object(campaign,'verify',verify),patch.object(campaign,'identity',contextlib.nullcontext),patch.object(campaign,'compact_access',lambda r:contextlib.nullcontext()),patch.object(campaign.old,'proof',lambda r,row:proof):yield campaign


def test_frozen_prune_and_eligible_checks_unchanged():
 assert ast.dump(ast.parse(inspect.getsource(fast.prune)))==ast.dump(ast.parse(inspect.getsource(old.prune)))
 expected=inspect.getsource(old.eligible).replace(" if any(root.rglob('journal_pending.json')):raise ValueError('pending_journal')", " pending,journals=journal_paths(root)\n if pending:raise ValueError('pending_journal')").replace(" for journal in root.rglob('progress.jsonl'):"," for journal in journals:").replace("Journal._prefix(None,journal.read_bytes())","journal_prefix(journal.read_bytes())")
 assert ast.dump(ast.parse(inspect.getsource(fast.eligible)))==ast.dump(ast.parse(expected))


@pytest.mark.parametrize('complete',[True,False])
def test_idempotence_closed_pack_and_same_materialized_record(tmp_path,complete):
 root,slot,proof=prepared(tmp_path,complete);old.build(root,slot,proof=proof);old.prune(root,slot,enabled=True)
 before=inventory(root)
 with isolated_campaign(root,proof) as campaign:
  assert campaign.maintain(root)==fast.maintain(root)==['base/g0/s0']
  assert fast.maintain(root)==['base/g0/s0']
 assert inventory(root)==before


@pytest.mark.parametrize('complete',[True,False])
def test_new_build_and_prune_original_semantics(tmp_path,complete):
 root,slot,proof=prepared(tmp_path,complete)
 record=old.build(root,slot,proof=proof)
 with fast.journal_cache() as memo:
  fast.prune(root,slot,enabled=True)
  assert old.verify_pack(root,slot)[0]==record
  assert memo.hits>0
 assert not list(slot.rglob('objects/*.json'))


@pytest.mark.parametrize('stage',['before_commit','after_commit','before_unlink','after_unlink','after_pruned'])
def test_interruption_replay_identical_protocol(tmp_path,stage):
 root,slot,proof=prepared(tmp_path)
 def crash(k):
  if k==stage:raise InterruptedError(stage)
 with pytest.raises(InterruptedError):
  old.build(root,slot,proof=proof,fault=crash);fast.prune(root,slot,enabled=True,fault=crash)
 old.build(root,slot,proof=proof);fast.prune(root,slot,enabled=True);old.verify_pack(root,slot)
 before=inventory(root);fast.prune(root,slot,enabled=True);assert inventory(root)==before


@pytest.mark.parametrize('kind',['record','manifest','summary','retained','pruned','forged_pruned','missing_commit','missing_done','missing_intent','pending','journal','active','unknown','temporary','reappeared_object'])
def test_closed_receipt_never_suffices_and_corruption_fails(tmp_path,kind):
 root,slot,proof=prepared(tmp_path);old.build(root,slot,proof=proof);old.prune(root,slot,enabled=True)
 pack=root/'compact_storage'/slot.relative_to(root)
 if kind in ('record','manifest','pruned'):(pack/(kind+'.json')).write_bytes(b'corrupt')
 elif kind=='summary':(slot/'summary.json').write_bytes(b'corrupt')
 elif kind=='retained':(slot/'encoding.json').write_bytes(b'corrupt')
 elif kind=='forged_pruned':v=s.sealed(pack/'pruned.json');v['removed_paths']+=1;replace(pack/'pruned.json',v)
 elif kind=='missing_commit':(pack/'commit.json').unlink()
 elif kind=='missing_done':next((pack/'steps').glob('*_done.json')).unlink()
 elif kind=='missing_intent':next((pack/'steps').glob('*_intent.json')).unlink()
 elif kind=='pending':(root/'journal/journal_pending.json').write_text('{}')
 elif kind=='journal':(root/'journal/progress.jsonl').write_bytes(b'broken')
 elif kind=='active':(slot/'evaluation/state.json').write_text(json.dumps(dict(active=0,finished=False)))
 elif kind=='unknown':s.publish(root/'invocations/unknown/start.json',{})
 elif kind=='temporary':(slot/'owned.tmp').write_text('unfinished')
 elif kind=='reappeared_object':
  e=s.sealed(pack/'manifest.json')['objects'][0];q=slot/e['path'];q.parent.mkdir(parents=True,exist_ok=True);q.write_text('reappeared')
 before=inventory(root)
 with isolated_campaign(root,proof):
  with pytest.raises((ValueError,OSError,KeyError)):fast.maintain(root)
 assert inventory(root)==before


def test_missing_pruned_receipt_recovers_only_from_bound_steps(tmp_path):
 root,slot,proof=prepared(tmp_path);old.build(root,slot,proof=proof);old.prune(root,slot,enabled=True)
 p=root/'compact_storage'/slot.relative_to(root)/'pruned.json';receipt=p.read_bytes();p.unlink()
 fast.prune(root,slot,enabled=True);assert p.read_bytes()==receipt;old.verify_pack(root,slot)


def test_missing_object_without_intent_blocks_before_any_new_deletion(tmp_path):
 root,slot,proof=prepared(tmp_path);old.build(root,slot,proof=proof);obj=next(slot.rglob('objects/*.json'));obj.unlink()
 remaining=inventory(root)
 with pytest.raises(ValueError):fast.prune(root,slot,enabled=True)
 assert inventory(root)==remaining


def test_exact_byte_cache_no_stat_trust_and_mutation_isolated(tmp_path):
 root,slot,proof=prepared(tmp_path);p=root/'journal/progress.jsonl';raw=p.read_bytes();saved=p.stat()
 with fast.journal_cache() as memo:
  fast.eligible(root,slot);fast.eligible(root,slot);assert memo.hits>0
  value=memo.prefix(raw);value[2]['kind']='mutated_by_caller';assert memo.prefix(raw)[2]['kind']!='mutated_by_caller'
  changed=raw.replace(b'slot_sealed',b'slot_sEaled');assert len(changed)==len(raw);p.write_bytes(changed);os.utime(p,ns=(saved.st_atime_ns,saved.st_mtime_ns))
  with pytest.raises(ValueError):fast.eligible(root,slot)
 assert fast._MEMO.get() is None


def test_journal_namespace_is_fresh_before_every_eligibility(tmp_path):
 root,slot,proof=prepared(tmp_path)
 with fast.journal_cache():
  fast.eligible(root,slot)
  new=root/'new/deep/journal_pending.json';new.parent.mkdir(parents=True);new.write_text('{}')
  with pytest.raises(ValueError,match='pending'):fast.eligible(root,slot)
  new.unlink();new=new.with_name('progress.jsonl');new.write_text('corrupt')
  with pytest.raises((ValueError,OSError)):fast.eligible(root,slot)


def test_namespace_matches_original_queries_and_memo_cap(tmp_path):
 for n in ('one/journal_pending.json','two/deep/progress.jsonl','three/other.json'):
  p=tmp_path/n;p.parent.mkdir(parents=True,exist_ok=True);p.write_text('')
 pending,journals=fast.journal_paths(tmp_path)
 assert set(pending)==set(tmp_path.rglob('journal_pending.json')) and set(journals)==set(tmp_path.rglob('progress.jsonl'))
 memo=fast.JournalMemo(limit=1);memo.prefix(b'');assert memo.used<=1
 with pytest.raises(ValueError):memo.prefix(b'broken')
 assert b'broken' not in memo.values


def test_pending_inserted_during_prune_stops_following_step(tmp_path):
 root,slot,proof=prepared(tmp_path);old.build(root,slot,proof=proof);before=len(list(slot.rglob('objects/*.json')))
 def fault(stage):
  if stage=='after_unlink':(root/'journal/journal_pending.json').write_text('{}')
 with fast.journal_cache(),pytest.raises(ValueError,match='pending'):fast.prune(root,slot,enabled=True,fault=fault)
 assert len(list(slot.rglob('objects/*.json')))==before-1


def test_explicit_pruning_enable_unchanged(tmp_path):
 root,slot,proof=prepared(tmp_path);old.build(root,slot,proof=proof)
 with pytest.raises(ValueError,match='explicit'):fast.prune(root,slot)
