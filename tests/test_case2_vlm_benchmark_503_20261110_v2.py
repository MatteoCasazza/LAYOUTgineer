"""Offline recovery qualification. No new real API, PyBullet or benchmark data."""
import builtins
import copy
import json
from pathlib import Path
import runpy
import shutil
import socket
import sys
import uuid

import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests')]
from thesis.experiments import case2_vlm_benchmark_503_20261110_v2 as b
from test_case2_vlm_benchmark_20261110_v1 import MockBackend as OldMock


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    original=builtins.__import__
    def guarded(name,*args,**kwargs):
        if name=='pybullet' or name.startswith(('pybullet.','google.genai')):
            raise AssertionError('real API/physics import forbidden')
        return original(name,*args,**kwargs)
    def no(*args,**kwargs):raise AssertionError('real network forbidden')
    monkeypatch.setattr(builtins,'__import__',guarded)
    monkeypatch.setattr(socket.socket,'connect',no)
    monkeypatch.setattr(socket,'create_connection',no)
    for name in b.old.transport.CREDENTIAL_NAMES:monkeypatch.delenv(name,raising=False)


@pytest.fixture
def factory():
    paths=[];claims=[]
    def parent():
        p=ROOT/'artifacts'/('case2_vlm_v2_benchmark_503_test_parent_'+uuid.uuid4().hex)
        shutil.copytree(b.PARENT,p);paths.append(p);claims.append(b.claim_path(p));return p
    def create(source=None):
        source=source or parent()
        root=ROOT/'artifacts'/('case2_vlm_v2_benchmark_503_test_child_'+uuid.uuid4().hex)
        paths.append(root);b.prepare(root,source=source,technical=True)
        return root,b.v.file_hash(root/'manifest.json'),source
    create.parent=parent
    yield create
    for p in paths:
        assert p.resolve().parent==(ROOT/'artifacts').resolve() and p.name.startswith('case2_vlm_v2_benchmark_503_test_')
        if p.exists():shutil.rmtree(p)
    for p in claims:
        assert p.resolve().parent==b.CLAIMS.resolve() and len(p.stem)==64
        if p.exists():p.unlink()


class Mock(OldMock):
    def __init__(self,root,method='base'):
        super().__init__(root,method);self.next_status=[];self.invalid_text=False;self.body_hashes=[]
    def send(self,request):
        self.body_hashes.append(b.v.digest(request))
        item=self.next_status.pop(0) if self.next_status else self.status
        if isinstance(item,BaseException):self.API_calls+=1;raise item
        if item!=200:
            self.API_calls+=1
            return item,json.dumps(dict(error=dict(code=item,status='UNAVAILABLE' if item==503 else 'BAD_REQUEST'))).encode()
        result=super().send(request)
        if self.invalid_text:
            envelope=json.loads(result[1]);envelope['candidates'][0]['content']['parts'][0]['text']='not JSON'
            return 200,json.dumps(envelope).encode()
        return result


def run(root,h,mock,through=0,retry=False,**kwargs):
    return b.resume(root,mock.method,expected_manifest_hash=h,execute=True,through=through,
        backend=mock,retry_verified_503=retry,**kwargs)


def test_exact_migration_and_no_budget_reset(factory):
    root,h,parent=factory();_,m=b.verify(root,h)
    assert m['maximum_logical_requests']==40 and m['maximum_HTTP_attempts']==80 and m['API_attempts_per_generation']==2
    assert m['slots_per_method']==80 and m['planned_slots']==160 and m['maximum_physical_calls']==160
    assert b.snapshot(parent)==b.snapshot(root/'imported_v1')==m['parent_files_sha256']
    d=b.directory(root,'base',0);source=b.directory(parent,'base',0);a=d/'http_attempts/000'
    for old,new in [('API_intent.json','intent.json'),('request.json','request.json'),('response_raw.bin','response_raw.bin'),
        ('HTTP_receipt.json','HTTP_receipt.json'),('provider_envelope.json','provider_envelope.json')]:
        assert (source/old).read_bytes()==(a/new).read_bytes()
    assert (source/'request.json').read_bytes()==(d/'request.json').read_bytes()
    s=b.accounting(root)
    assert s['total']==dict(logical_reserved=1,HTTP_attempts_reserved=1,reserved_slots=4)
    assert s['methods']['base']['sealed_slots']==s['methods']['rcp']['sealed_slots']==0
    assert list((root/'imported_v1/checkpoints').glob('*.json'))
    assert (a/'request_wire_reconstructed.bin').read_bytes()==b.wire_bytes(b.load(source/'request.json'))


def test_all_scientific_fields_and_g0_payloads_match_v1(factory):
    root,h,parent=factory();_,m=b.verify(root,h);pm=b.load(parent/'manifest.json')
    for key,value in pm.items():
        if key not in b.CHANGED_FIELDS|{'technical_fake_only'}:assert m[key]==value
    d=b.directory(root,'base',0);b.old.context(root,'base',0)
    bundle=b.load(root/'context.json');plan=b.load(d/'plan.json');fb=b.load(d/'feedback.json')
    base=b.old.make_prompt('base',bundle,plan,fb);rcp=b.old.make_prompt('rcp',bundle,plan,fb)
    assert b.v.strip_rcp(rcp)==base==(d/'prompt.txt').read_text()
    assert b.v.response_schema(plan,bundle)==b.load(d/'schema.json')


def test_imported_503_requires_explicit_flag_and_reuses_logical_reservation(factory):
    root,h,_=factory();mock=Mock(root)
    with pytest.raises(RuntimeError,match='explicit_retry_flag'):run(root,h,mock)
    assert mock.API_calls==mock.physical_calls==0
    assert run(root,h,mock,retry=True)['sealed_slots']==4
    assert mock.API_calls==1 and mock.physical_calls==4
    assert b.accounting(root)['methods']['base']['HTTP_attempts_reserved']==2
    assert b.accounting(root)['methods']['base']['logical_reserved']==1
    assert run(root,h,mock,retry=True)['sealed_slots']==4 and mock.API_calls==1


def test_second_503_exhausts_exactly_two_including_import(factory):
    root,h,_=factory();mock=Mock(root);mock.status=503
    with pytest.raises(RuntimeError):run(root,h,mock,retry=True)
    with pytest.raises(RuntimeError,match='exhausted'):run(root,h,mock,retry=True)
    assert mock.API_calls==1 and mock.physical_calls==0
    assert b.accounting(root)['total']['HTTP_attempts_reserved']==2


def test_RCP_same_policy_new_503_stops_before_second_call(factory):
    root,h,_=factory();mock=Mock(root);run(root,h,mock,retry=True)
    mock.method='rcp';mock.status=503
    with pytest.raises(RuntimeError):run(root,h,mock,retry=True)
    assert mock.API_calls==2  # Base retry + RCP first, no immediate second RCP send
    with pytest.raises(RuntimeError,match='explicit_retry_flag'):run(root,h,mock)
    mock.status=200
    assert run(root,h,mock,retry=True)['sealed_slots']==4
    state=b.accounting(root)
    assert state['methods']['base']['HTTP_attempts_reserved']==state['methods']['rcp']['HTTP_attempts_reserved']==2
    assert mock.API_calls==3 and mock.physical_calls==8


@pytest.mark.parametrize('status',[400,401,429,500,502])
def test_non503_never_retried(factory,status):
    root,h,_=factory();mock=Mock(root);run(root,h,mock,retry=True)
    mock.method='rcp';mock.status=status
    with pytest.raises(RuntimeError):run(root,h,mock)
    with pytest.raises(RuntimeError,match='not_retryable'):run(root,h,mock,retry=True)
    assert b.accounting(root)['methods']['rcp']['HTTP_attempts_reserved']==1 and mock.API_calls==2


def test_timeout_without_durable_response_blocks_all_retries(factory):
    root,h,_=factory();mock=Mock(root);mock.next_status=[TimeoutError('offline placeholder')]
    with pytest.raises(TimeoutError):run(root,h,mock,retry=True)
    with pytest.raises(RuntimeError,match='uncertain_HTTP'):run(root,h,mock,retry=True)
    state=b.accounting(root)['methods']['base']
    assert state['HTTP_attempts_reserved']==2 and state['HTTP_receipts_verified']==1 and state['uncertain_HTTP_intents']==1
    assert mock.API_calls==1


def test_invalid_200_has_no_retry_and_consumes_four(factory):
    root,h,_=factory();mock=Mock(root);mock.invalid_text=True
    assert run(root,h,mock,retry=True)['sealed_slots']==4
    assert mock.API_calls==1 and mock.physical_calls==0
    assert all(r['J'] is None for r in b.old.history(root,'base'))
    run(root,h,mock,retry=True);assert mock.API_calls==1


def test_truncated_200_stops_without_retry(factory):
    root,h,_=factory();mock=Mock(root);mock.finish='MAX_TOKENS'
    with pytest.raises(RuntimeError,match='invalid_200'):run(root,h,mock,retry=True)
    with pytest.raises(RuntimeError,match='invalid_200'):run(root,h,mock,retry=True)
    assert mock.API_calls==1


@pytest.mark.parametrize('stage',['after_response','after_summary'])
def test_durable_restart_no_duplicate_API_or_physics(factory,stage):
    root,h,_=factory();mock=Mock(root)
    def fault(event,g,i):
        if event==stage:raise RuntimeError('offline interruption')
    with pytest.raises(RuntimeError):run(root,h,mock,retry=True,fault=fault)
    assert run(root,h,mock)['sealed_slots']==4
    assert mock.API_calls==1 and mock.physical_calls==4


def test_uncertain_physics_never_repeated(factory):
    root,h,_=factory();mock=Mock(root);mock.fail_physical=True
    with pytest.raises(RuntimeError):run(root,h,mock,retry=True)
    mock.fail_physical=False
    with pytest.raises(RuntimeError,match='uncertain_physical'):run(root,h,mock,retry=True)
    assert mock.API_calls==mock.physical_calls==1


def test_reconstruct_success_from_archived_200_without_network(factory):
    root,h,_=factory();mock=Mock(root)
    b.capture(root,'base',0,mock)  # fixture stops at archived response boundary
    assert not (b.directory(root,'base',0)/'response.json').exists()
    assert run(root,h,mock)['sealed_slots']==4 and mock.API_calls==1


@pytest.mark.parametrize('missing',['HTTP_receipt.json','provider_envelope.json','response_raw.bin'])
def test_incomplete_import_evidence_stops_before_new_root(factory,missing):
    parent=factory.parent();(b.directory(parent,'base',0)/missing).unlink()
    with pytest.raises((ValueError,FileNotFoundError)):factory(source=parent)
    assert not b.claim_path(parent).exists()


@pytest.mark.parametrize('target',['request','raw','receipt','envelope','prior_result'])
def test_ambiguous_or_tampered_parent_not_migrated(factory,target):
    parent=factory.parent();d=b.directory(parent,'base',0)
    if target=='request':(d/'request.json').write_bytes((d/'request.json').read_bytes()+b' ')
    elif target=='raw':(d/'response_raw.bin').write_bytes(b'{}')
    elif target=='prior_result':b.publish(d/'slot_000/physical_intent.json',dict(offline_only=True))
    else:
        p=d/('HTTP_receipt.json' if target=='receipt' else 'provider_envelope.json');data=b.load(p);p.unlink()
        if target=='receipt':data['status_code']=200
        else:data['error']['status']='UNKNOWN'
        b.publish(p,data)
    with pytest.raises((ValueError,FileNotFoundError)):factory(source=parent)
    assert not b.claim_path(parent).exists()


def test_parent_and_import_copies_immutable_and_single_child_claim(factory):
    root,h,parent=factory();before=b.snapshot(parent)
    with pytest.raises(FileExistsError):factory(source=parent)
    mock=Mock(root);run(root,h,mock,retry=True)
    assert b.snapshot(parent)==before
    assert b.verify(root,h)[1]['parent_files_sha256']==before
    p=root/'imported_v1/base/generation_000/response_raw.bin';p.write_bytes(b'{}')
    with pytest.raises(ValueError):b.verify(root,h)


@pytest.mark.parametrize('target',['active_request','active_raw','parent','manifest','claim'])
def test_integrity_is_revalidated(factory,target):
    root,h,parent=factory()
    if target=='active_request':p=b.directory(root,'base',0)/'request.json'
    elif target=='active_raw':p=b.directory(root,'base',0)/'http_attempts/000/response_raw.bin'
    elif target=='parent':p=parent/'scene.png'
    elif target=='manifest':p=root/'manifest.json'
    else:p=b.claim_path(parent)
    p.write_bytes(p.read_bytes()+b'X')
    with pytest.raises((ValueError,json.JSONDecodeError)):b.verify(root,h)


def test_execution_order_is_enforced(factory):
    root,h,_=factory();mock=Mock(root,'rcp')
    with pytest.raises(ValueError,match='Base_g0_first'):run(root,h,mock)
    mock.method='base';run(root,h,mock,retry=True)
    with pytest.raises(ValueError,match='RCP_g19'):run(root,h,mock,through=1)
    assert mock.API_calls==1


def test_full_40_logicals_80_HTTP_including_import_no_physics(factory):
    root,h,_=factory();mock=Mock(root);mock.malformed=True
    for method,through in [('base',0),('rcp',0),('rcp',19),('base',19)]:
        mock.method=method
        for g in range(through+1):
            if len([r for r in b.old.history(root,method) if r['generation']==g])==4:continue
            mock.next_status=[200] if method=='base' and g==0 else [503,200]
            if not (method=='base' and g==0):
                with pytest.raises(RuntimeError):run(root,h,mock,through=g)
            run(root,h,mock,through=g,retry=True)
    state=b.accounting(root)
    assert state['total']==dict(logical_reserved=40,HTTP_attempts_reserved=80,reserved_slots=160)
    assert all(s['sealed_slots']==80 and s['HTTP_attempts_reserved']==40 for s in state['methods'].values())
    assert mock.API_calls==79 and mock.physical_calls==0  # plus one imported real 503
    for method in b.old.METHODS:
        mock.method=method;run(root,h,mock,through=19,retry=True)
    assert mock.API_calls==79


def test_mocks_cannot_enter_production_and_no_unqualified_execution(factory):
    root,h,_=factory();mock=Mock(root)
    with pytest.raises(ValueError):b.resume(root,'base',expected_manifest_hash=h,backend=mock)
    with pytest.raises(ValueError,match='mock_production'):b.resume(root,'base',expected_manifest_hash=h,execute=True)
    assert mock.API_calls==0


def test_cli_requires_all_gates_before_any_lookup():
    cli=runpy.run_path(str(ROOT/'scripts/case2/vlm_v2_benchmark_503_20261110_v2.py'))
    for args in (['run','--root','unread'],['run','--root','unread','--method','base','--execute-api'],
        ['verify','--root','unread','--retry-verified-503']):
        with pytest.raises(SystemExit) as exc:cli['main'](args)
        assert exc.value.code==2


def test_accounting_uses_immutable_reservations_without_physics_rehash(factory,monkeypatch):
    root,_,_=factory()
    def expensive(*args):raise AssertionError('accounting must not scan native physics')
    monkeypatch.setattr(b.old,'history',expensive)
    assert b.accounting(root)['total']['HTTP_attempts_reserved']==1


def test_verify_still_checks_all_scientific_slot_artifacts(factory):
    root,h,_=factory();mock=Mock(root);run(root,h,mock,retry=True)
    p=b.directory(root,'base',0,0)/'encoding.json'
    p.write_bytes(p.read_bytes()+b' ')
    with pytest.raises(ValueError,match='slot_artifact_changed'):b.verify(root,h)
