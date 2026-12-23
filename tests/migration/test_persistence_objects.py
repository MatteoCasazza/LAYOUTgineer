"""Fresh synthetic boundaries and objects only: no old checkpoint or physics."""
import copy
import json
import os
from pathlib import Path
from types import SimpleNamespace

import pytest
from thesis.persistence.checkpoints import objects_v2 as objects
from thesis.persistence import atomic_io as io
from thesis.benchmarks import case2_cycle_checkpoint as v1
from thesis.benchmarks import case2_cycle_checkpoint_v2 as v2
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from test_persistence_primitives import baseline


def boundary():
    inventory={f'P{i}':'installed_goal' if i==0 else 'source' for i in range(8)}
    parts={pid:dict(phase='released' if pid=='P0' else 'source',holder=None,
                   attachment=None,world_transform=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]) for pid in inventory}
    state=dict(time_s=0.,inventory=inventory,parts=parts,
               robots={r:dict(holding=None,tool_closed=False,q=[0.]*6) for r in ('UR5e','Fanuc')})
    return dict(identity=dict(fixture_only=True,seed=7,source_revision='synthetic_offline_v1'),
                next_action_index=0,completed_action_ids=[],state=state,
                consumed=dict(samples=7,segments=2,ik_trials=3,cad_verifications=0,wall_time_s=1.25),
                history={k:[] for k in v2.FIELDS})


def compact_boundary():
    p=boundary();p.pop('history')
    p.update(history_summary=dict(actions=[],inventory_transitions=[]),
             history_counts=dict.fromkeys(v2.FIELDS,0),evidence=[])
    return p


@pytest.mark.parametrize('which',['case1','boundary_v1'])
def test_text_formats_and_failure_order_match_frozen_writer(tmp_path,which,monkeypatch):
    data={'z':None,'a':[-0.0,1.2345678901234567],'text':'café'}
    if which=='case1':
        old=baseline('case1').atomic_write_json;new=io.atomic_result_json
    else:old=baseline('boundary_v1').write;new=v1.write
    snapshots=[]
    for name,write in [('old',old),('new',new)]:
        directory=tmp_path/name;directory.mkdir();target=directory/'checkpoint.json'
        write(target,data);snapshots.append(target.read_bytes())
        with monkeypatch.context() as m:
            def fail(*a):raise OSError('replace_failure')
            m.setattr(os,'replace',fail)
            with pytest.raises(OSError,match='replace_failure'):write(target,{'new':True})
        assert target.read_bytes()==snapshots[-1] and not list(directory.glob('*.tmp'))
    assert snapshots[0]==snapshots[1]


def test_result_nan_acceptance_is_preserved_and_text_v1_rejects_it(tmp_path):
    a=tmp_path/'old';b=tmp_path/'new'
    baseline('case1').atomic_write_json(a,{'J':float('nan')})
    io.atomic_result_json(b,{'J':float('nan')})
    assert a.read_bytes()==b.read_bytes() and b'NaN' in b.read_bytes()
    before=b.read_bytes()
    with pytest.raises(ValueError):io.atomic_text_json_v1(b,{'J':float('nan')})
    assert b.read_bytes()==before and not list(tmp_path.glob('*.tmp'))


def test_object_bytes_refs_existing_identity_and_mtime_match_baseline(tmp_path):
    value={'schema':v2.EVIDENCE,'action_id':'fixture','history':{},'null':None}
    results=[]
    for name,put,resolve in [('old',baseline('boundary_v2')._put,baseline('boundary_v2')._object_path),
                             ('new',objects.put,objects.object_path)]:
        target=tmp_path/name/'manifest.json';ref=put(target,value);blob=resolve(target,ref)
        before=blob.stat().st_mtime_ns
        assert put(target,value)==ref and blob.stat().st_mtime_ns==before
        results.append((ref,blob.read_bytes()))
    assert results[0]==results[1]


@pytest.mark.parametrize('race',['valid','corrupted'])
def test_create_if_absent_race_verifies_never_replaces(tmp_path,monkeypatch,race):
    target=tmp_path/'manifest.json';actual=os.link;published=[]
    def race_link(source,destination):
        raw=Path(source).read_bytes() if race=='valid' else b'corrupt'
        Path(destination).write_bytes(raw);published.append(raw)
        raise FileExistsError('simulated_competing_publisher')
    with monkeypatch.context() as m:
        m.setattr(os,'link',race_link)
        if race=='valid':ref=objects.put(target,{'x':1})
        else:
            with pytest.raises(ValueError,match='evidence_integrity_mismatch'):objects.put(target,{'x':1})
    blobs=list((tmp_path/'objects').glob('*.json'))
    assert len(blobs)==1 and blobs[0].read_bytes()==published[0]
    assert not list(tmp_path.rglob('*.tmp'))


@pytest.mark.parametrize('mutation',['missing','bytes','length','digest','traversal'])
def test_object_integrity_failure_is_explicit(tmp_path,mutation):
    target=tmp_path/'manifest.json';ref=objects.put(target,{'value':1});blob=objects.object_path(target,ref)
    if mutation=='missing':blob.unlink()
    elif mutation=='bytes':blob.write_bytes(b'!'+blob.read_bytes()[1:])
    elif mutation=='length':ref['bytes']+=1
    elif mutation=='digest':ref['sha256']='F'*64
    else:ref['sha256']='../escape'
    with pytest.raises(ValueError,match='evidence_'):objects.verify(target,ref)


@pytest.mark.parametrize('stage',['after_evidence','before_manifest_replace'])
def test_no_in_memory_pending_commit_before_manifest_publication(tmp_path,stage):
    target=tmp_path/'manifest.json';p=compact_boundary();v2.write(target,p);before=target.read_bytes()
    operation=dict(schema=v2.EVIDENCE,action_id='fixture',history={k:[] for k in v2.FIELDS})
    p['_pending']=[operation];p['_context']={'evidence':[]};saved=copy.deepcopy(p)
    def fail(point):
        if point==stage:raise OSError('interrupted_publication')
    with pytest.raises(OSError):v2.write(target,p,fault=fail)
    assert p==saved and target.read_bytes()==before
    assert v2.read(target,p['identity'],[])['next_action_index']==0
    assert list((tmp_path/'objects').glob('*.json'))  # published orphan is retained


@pytest.mark.parametrize('mutation',['truncated','schema','hash','budget','cursor','incomplete','identity'])
def test_compact_checkpoint_rejects_bad_fixture(tmp_path,mutation):
    target=tmp_path/'manifest.json';p=compact_boundary();v2.write(target,p);env=json.loads(target.read_bytes())
    if mutation=='truncated':target.write_bytes(b'{')
    else:
        if mutation=='schema':env['schema']='unsupported'
        elif mutation=='hash':env['sha256']='0'*64
        elif mutation=='identity':env['payload']['identity']['seed']=99
        else:
            if mutation=='budget':env['payload']['consumed']['samples']=-1
            elif mutation=='cursor':env['payload']['next_action_index']=1
            else:env['payload'].pop('history_summary')
            env['sha256']=fingerprint(env['payload'])
        target.write_bytes(v2._encode(env))
    with pytest.raises((ValueError,KeyError,json.JSONDecodeError)):v2.read(target,p['identity'],[])


def test_checkpoint_state_restore_does_not_spend_or_change_budget(tmp_path):
    p=boundary();target=tmp_path/'state.json';v1.write(target,p);saved=v1.read(target,p['identity'],[]);before=target.read_bytes()
    applied=[];backend=SimpleNamespace(goals={'P0':p['state']['parts']['P0']['world_transform']},apply=applied.append)
    engine=SimpleNamespace(state={},backend=backend);result={};cost=copy.deepcopy(saved['consumed'])
    v1.restore(saved,engine,result)
    assert applied==[p['state']] and engine.state==p['state']
    assert saved['consumed']==cost and target.read_bytes()==before
    assert result=={'actions':[],'operations':[]}


def test_current_identity_explicitly_pins_extracted_sources():
    class FixtureBackend:pass
    ledger=SimpleNamespace(task=SimpleNamespace(limit=7),candidate=SimpleNamespace(limit=9))
    value=v1.identity({},dict(input_sha256='fixture'),dict(sha256='fixture'),7,{},ledger,FixtureBackend)
    files=list((v1.ROOT/'src/thesis/persistence').rglob('*.py'))
    assert files and all(str(p) in value['runtime_sha256'] for p in files)
    assert all(value['runtime_sha256'][str(p)]==v2.file_sha(p) for p in files)


def test_offline_example_roundtrip_and_existing_output_protection(tmp_path):
    import importlib.util
    source=Path(__file__).resolve().parents[2]/'examples/offline_persistence.py'
    spec=importlib.util.spec_from_file_location('offline_persistence_fixture',source)
    example=importlib.util.module_from_spec(spec);spec.loader.exec_module(example)
    output=tmp_path/'example';receipt=example.run(output)
    assert receipt['next_draws_equal'] and receipt['restored_state_equal']
    assert receipt['completed_evaluations']==0 and receipt['budget']==3
    assert receipt['provider_calls']==receipt['native_calls']==0
    before={p.name:p.read_bytes() for p in output.iterdir()}
    with pytest.raises(FileExistsError):example.run(output)
    assert {p.name:p.read_bytes() for p in output.iterdir()}==before
