"""Compact checkpoints: migration, lazy resume, immutable evidence and crash safety."""
import copy
import json
from pathlib import Path
from types import SimpleNamespace
import pytest
from thesis.benchmarks import case2_cycle_checkpoint_v2 as store
from test_case2_cycle_portfolio_resume import evaluate,InterruptedFake
from test_case2_cycle_actions import candidate

@pytest.fixture(autouse=True)
def no_physics(monkeypatch):
    import pybullet
    monkeypatch.setattr(pybullet,'connect',lambda *a,**kw:pytest.fail('No physics'))
    InterruptedFake.stop_at=None;InterruptedFake.instances=[]
    yield
    InterruptedFake.stop_at=None

@pytest.fixture
def migrated(tmp_path):
    source=tmp_path/'v1.json';target=tmp_path/'v2'/'manifest.json'
    InterruptedFake.stop_at=(None,'park_Fanuc_after_P5')
    first=evaluate(source)
    assert first['evaluation_status']=='execution_interrupted'
    old=json.loads(source.read_bytes())['payload'];before=source.read_bytes()
    p=store.migrate(source,target,candidate()['schedule']['actions'])
    assert source.read_bytes()==before
    return source,target,old,p

def test_migration_lossless_and_one_time_only(migrated):
    source,target,old,p=migrated
    expanded=store.expand(target,p['identity'],candidate()['schedule']['actions'],original_identity=True)
    assert expanded==old
    assert target.stat().st_size<source.stat().st_size/2
    assert len(p['evidence'])==5
    with pytest.raises(ValueError,match='destination_exists'):
        store.migrate(source,target,candidate()['schedule']['actions'])

def test_resume_hashes_evidence_without_JSON_decoding_history(migrated,monkeypatch):
    _,target,old,p=migrated;calls=[];original=json.loads
    actions=candidate()['schedule']['actions']
    def decode(raw,*a,**kw):calls.append(len(raw));return original(raw,*a,**kw)
    monkeypatch.setattr(store.json,'loads',decode)
    loaded=store.read(target,p['identity'],actions)
    assert calls==[target.stat().st_size]
    assert 'history' not in loaded and loaded['state']==old['state']

def test_cost_update_never_rewrites_immutable_operations(migrated):
    _,target,_,p=migrated
    files={f:(f.stat().st_mtime_ns,f.read_bytes()) for f in (target.parent/'objects').glob('*.json')}
    p=store.read(target,p['identity'],candidate()['schedule']['actions'])
    p['consumed']['samples']+=1;store.write(target,p)
    assert all((f.stat().st_mtime_ns,f.read_bytes())==saved for f,saved in files.items())

def test_interruption_before_manifest_replace_preserves_previous_boundary(migrated):
    _,target,_,p=migrated;before=target.read_bytes()
    p['consumed']['samples']+=1
    def fail(stage):
        if stage=='before_manifest_replace':raise RuntimeError('power_loss')
    with pytest.raises(RuntimeError,match='power_loss'):store.write(target,p,fault=fail)
    assert target.read_bytes()==before
    store.read(target,p['identity'],candidate()['schedule']['actions'])
    assert not list(target.parent.glob('*.tmp'))

def test_interrupted_blob_publication_does_not_publish_a_partial_operation(migrated):
    _,target,_,p=migrated;before=target.read_bytes()
    p['_pending']=[{'schema':store.EVIDENCE,'action_id':'orphan',
        'history':{k:[] for k in store.FIELDS},'runtime_evidence':{'probe':[1]}}]
    def fail(stage):raise RuntimeError('after_blob')
    with pytest.raises(RuntimeError):store.write(target,p,fault=fail)
    assert target.read_bytes()==before
    assert store.read(target,p['identity'],candidate()['schedule']['actions'])['next_action_index']==5

@pytest.mark.parametrize('mutation',['missing','bytes','manifest','identity'])
def test_corruption_or_missing_evidence_is_rejected_before_scene(migrated,mutation):
    _,target,_,p=migrated
    blob=store._object_path(target,p['evidence'][0]);expected=copy.deepcopy(p['identity'])
    if mutation=='missing':blob.unlink()
    elif mutation=='bytes':
        data=bytearray(blob.read_bytes());data[len(data)//2]^=1;blob.write_bytes(data)
    elif mutation=='manifest':
        env=json.loads(target.read_bytes());env['payload']['state']['time_s']+=1
        target.write_text(json.dumps(env))
    else:expected['seed']+=1
    with pytest.raises(ValueError):store.read(target,expected,candidate()['schedule']['actions'])
    if mutation in ('missing','bytes','manifest'):
        InterruptedFake.instances=[]
        result=evaluate(target,resume=True,checkpoint_format='v2')
        assert result['evaluation_status']=='configuration_error' and not InterruptedFake.instances

def test_round_trip_resume_skips_completed_actions_and_extended_report_is_explicit(migrated):
    _,target,old,p=migrated;InterruptedFake.stop_at=None
    reference=evaluate()
    resumed=evaluate(target,resume=True,checkpoint_format='v2')
    assert resumed['evaluation_status']=='pass',resumed.get('error') or resumed['failure_reasons']
    assert resumed['resumed_from_action_index']==5
    assert resumed['state']==reference['state'] and resumed['makespan_s']==reference['makespan_s']
    assert resumed['archived_evidence']['history_materialized'] is False
    assert not any(task in ('P1','P2','P3','P4','P5') for _,_,task,_ in InterruptedFake.instances[-1].plans)
    assert len(resumed['inventory_transitions'])==7
    expanded=store.expand(target,p['identity'],candidate()['schedule']['actions'])
    assert len(expanded['history']['connections'])==45
    assert expanded['history']['connections'][:30]==old['history']['connections']
    assert expanded['state']==resumed['state']

def test_native_v2_capture_and_interrupted_resume(tmp_path):
    target=tmp_path/'manifest.json';InterruptedFake.stop_at=('P2','pre_grasp')
    first=evaluate(target,checkpoint_format='v2')
    assert first['evaluation_status']=='execution_interrupted',first.get('error')
    envelope=json.loads(target.read_bytes());p=envelope['payload']
    assert p['next_action_index']==1 and len(p['evidence'])==1
    first_blob=store._object_path(target,p['evidence'][0]);before=first_blob.stat().st_mtime_ns
    InterruptedFake.stop_at=None
    second=evaluate(target,resume=True,checkpoint_format='v2')
    assert second['evaluation_status']=='pass',second.get('error') or second['failure_reasons']
    assert first_blob.stat().st_mtime_ns==before
    loaded=store.read(target,p['identity'],candidate()['schedule']['actions'])
    assert loaded['next_action_index']==10 and len(loaded['evidence'])==10

def test_migration_cannot_change_seed_or_domain(migrated,tmp_path):
    source,_,old,_=migrated;identity=copy.deepcopy(old['identity']);identity['seed']+=1
    with pytest.raises(ValueError,match='identity_change_forbidden'):
        store.migrate(source,tmp_path/'bad'/'manifest.json',candidate()['schedule']['actions'],identity_value=identity)

def test_failed_fsync_during_manifest_write_keeps_old_checkpoint(migrated,monkeypatch):
    _,target,_,p=migrated;before=target.read_bytes()
    def fail(*a):raise OSError('interrupted_fsync')
    with monkeypatch.context() as scoped:
        scoped.setattr(store.os,'fsync',fail)
        with pytest.raises(OSError,match='interrupted_fsync'):store.write(target,p)
    assert target.read_bytes()==before and not list(target.parent.glob('*.tmp'))
    store.read(target,p['identity'],candidate()['schedule']['actions'])
