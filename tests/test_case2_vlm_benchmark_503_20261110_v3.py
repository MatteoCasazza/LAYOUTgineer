"""V3 technical transport/backoff fixtures; no real network, wait or physics."""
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
from thesis.experiments import case2_vlm_benchmark_503_20261110_v3 as b
from test_case2_vlm_benchmark_503_20261110_v2 import Mock


class FakeClock:
    def __init__(self):self.t=100000.;self.m=0.;self.sleeps=[];self.after_sleep=None
    def now(self):return self.t
    def monotonic(self):return self.m
    def sleep(self,s):
        self.sleeps.append(s);self.m+=s;self.t+=s
        if self.after_sleep:self.after_sleep(self)


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    original=builtins.__import__
    def guarded(name,*a,**kw):
        fromlist=kw.get('fromlist',a[2] if len(a)>2 else ()) or ()
        if name=='pybullet' or name.startswith(('pybullet.','google.genai')) or (name=='google' and 'genai' in fromlist):raise AssertionError('real API/physics prohibited')
        return original(name,*a,**kw)
    def no(*a,**kw):raise AssertionError('real network or sleep prohibited')
    monkeypatch.setattr(builtins,'__import__',guarded)
    monkeypatch.setattr(socket.socket,'connect',no);monkeypatch.setattr(socket,'create_connection',no)
    monkeypatch.setattr(b.Clock,'sleep',no)
    for name in b.old.transport.CREDENTIAL_NAMES:monkeypatch.delenv(name,raising=False)


@pytest.fixture
def factory():
    parents=[];children=[]
    def parent():
        p=ROOT/'artifacts'/('case2_vlm_v2_benchmark_503v3_test_parent_'+uuid.uuid4().hex)
        shutil.copytree(b.PARENT,p);parents.append(p);return p
    def create(source=None):
        source=source or parent()
        root=ROOT/'artifacts'/('case2_vlm_v2_benchmark_503v3_test_child_'+uuid.uuid4().hex)
        children.append(root);b.prepare(root,source=source,technical=True)
        return root,b.v.file_hash(root/'manifest.json'),source
    create.parent=parent
    yield create
    for p in children+parents:
        assert p.resolve().parent==(ROOT/'artifacts').resolve() and p.name.startswith('case2_vlm_v2_benchmark_503v3_test_')
        if p.exists():shutil.rmtree(p)
    for p in parents:
        c=b.claim_path(p)
        assert c.resolve().parent==b.CLAIMS.resolve()
        if c.exists():c.unlink()


def run(root,h,mock,clock=None,through=0,**kw):
    return b.resume(root,mock.method,expected_manifest_hash=h,execute=True,through=through,backend=mock,clock=clock or FakeClock(),**kw)


def test_two_imported_attempts_are_distinct_counted_and_byte_identical(factory):
    root,h,parent=factory();_,m=b.verify(root,h)
    assert b.prev.snapshot(parent)==b.prev.snapshot(root/'imported_v2')==m['parent_files_sha256']
    s=b.directory(parent,'base',0);d=b.directory(root,'base',0)
    assert (s/'request.json').read_bytes()==(d/'request.json').read_bytes()
    for n in range(2):
        for p in (s/'http_attempts'/f'{n:03d}').iterdir():
            assert p.read_bytes()==(d/'http_attempts'/f'{n:03d}'/p.name).read_bytes()
    assert b.accounting(root)['total']==dict(logical_reserved=1,HTTP_attempts_reserved=2,reserved_slots=4)
    assert m['maximum_HTTP_attempts']==200 and m['planned_slots']==160 and m['slots_per_method']==80


def test_scientific_settings_prompt_schema_and_request_unchanged(factory):
    root,h,parent=factory();_,m=b.verify(root,h)
    original=b.load(Path(m['V1_root'])/'manifest.json')
    for key,value in original.items():
        if key not in b.SCIENTIFIC_EXCEPTIONS:assert m[key]==value
    d=b.directory(root,'base',0);bundle=b.load(root/'context.json');plan=b.load(d/'plan.json');fb=b.load(d/'feedback.json')
    base=b.old.make_prompt('base',bundle,plan,fb);rcp=b.old.make_prompt('rcp',bundle,plan,fb)
    assert b.v.strip_rcp(rcp)==base==(d/'prompt.txt').read_text()
    assert b.load(d/'schema.json')==b.v.response_schema(plan,bundle)


def test_third_attempt_waits_60_then_success_no_budget_reset(factory):
    root,h,_=factory();mock=Mock(root);clock=FakeClock()
    assert run(root,h,mock,clock)['sealed_slots']==4
    assert sum(clock.sleeps)==60 and max(clock.sleeps)<=5
    assert mock.API_calls==1 and mock.physical_calls==4
    assert b.accounting(root)['total']==dict(logical_reserved=1,HTTP_attempts_reserved=3,reserved_slots=4)
    run(root,h,mock,FakeClock());assert mock.API_calls==1 and mock.physical_calls==4


def test_imported_two_plus_three_503_exhaust_five_never_six(factory):
    root,h,_=factory();mock=Mock(root);mock.status=503;clock=FakeClock()
    with pytest.raises(RuntimeError,match='five_HTTP'):run(root,h,mock,clock)
    assert sum(clock.sleeps)==60+120+240 and mock.API_calls==3 and mock.physical_calls==0
    with pytest.raises(RuntimeError,match='five_HTTP'):run(root,h,mock,FakeClock())
    assert mock.API_calls==3 and b.accounting(root)['total']['HTTP_attempts_reserved']==5


def test_fresh_RCP_has_30_60_120_240_same_policy(factory):
    root,h,_=factory();mock=Mock(root);run(root,h,mock)
    mock.method='rcp';mock.next_status=[503,503,503,503,200];clock=FakeClock()
    assert run(root,h,mock,clock)['sealed_slots']==4
    assert sum(clock.sleeps)==450
    d=b.directory(root,'rcp',0)
    waits=[b.load(p)['minimum_s'] for p in sorted((d/'backoff').glob('before_*/*/intent.json'))]
    assert waits==[30,60,120,240]
    assert b.accounting(root)['methods']['rcp']['HTTP_attempts_reserved']==5


@pytest.mark.parametrize('status',[400,401,429,500,502,504])
def test_other_HTTP_never_retried(factory,status):
    root,h,_=factory();mock=Mock(root);mock.status=status
    with pytest.raises(RuntimeError):run(root,h,mock)
    with pytest.raises(RuntimeError):run(root,h,mock)
    assert mock.API_calls==1 and b.accounting(root)['methods']['base']['HTTP_attempts_reserved']==3


def test_timeout_after_intent_no_further_retry(factory):
    root,h,_=factory();mock=Mock(root);mock.next_status=[TimeoutError('technical timeout')]
    with pytest.raises(TimeoutError):run(root,h,mock)
    with pytest.raises(RuntimeError,match='uncertain_HTTP'):run(root,h,mock)
    assert mock.API_calls==1
    s=b.accounting(root)['methods']['base'];assert s['HTTP_attempts_reserved']==3 and s['HTTP_receipts_verified']==2


@pytest.mark.parametrize('mode',['invalid_text','truncated','invalid_envelope'])
def test_invalid_200_not_retried(factory,mode):
    root,h,_=factory();mock=Mock(root)
    if mode=='invalid_text':
        mock.invalid_text=True
        assert run(root,h,mock)['sealed_slots']==4  # unchanged v1 invalid-batch accounting
    elif mode=='truncated':
        mock.finish='MAX_TOKENS'
        with pytest.raises(RuntimeError):run(root,h,mock)
        with pytest.raises(RuntimeError):run(root,h,mock)
    else:
        def send(request):mock.API_calls+=1;return 200,b'not JSON'
        mock.send=send
        with pytest.raises(ValueError):run(root,h,mock)
        with pytest.raises((ValueError,FileNotFoundError)):run(root,h,mock)
    assert mock.API_calls==1 and mock.physical_calls==0


@pytest.mark.parametrize('stage',['after_response','after_summary'])
def test_restart_after_durable_boundary_never_duplicates(factory,stage):
    root,h,_=factory();mock=Mock(root)
    def fault(event,g,i):
        if event==stage:raise RuntimeError('technical interruption')
    with pytest.raises(RuntimeError):run(root,h,mock,fault=fault)
    clock=FakeClock();assert run(root,h,mock,clock)['sealed_slots']==4
    assert mock.API_calls==1 and mock.physical_calls==4 and not clock.sleeps


def test_restart_interrupted_backoff_repeats_full_wait_without_HTTP_reservation(factory):
    root,h,_=factory();mock=Mock(root);clock=FakeClock()
    def stop(c):
        if c.m>=15:raise KeyboardInterrupt()
    clock.after_sleep=stop
    with pytest.raises(KeyboardInterrupt):run(root,h,mock,clock)
    assert mock.API_calls==0 and b.accounting(root)['total']['HTTP_attempts_reserved']==2
    resumed=FakeClock();run(root,h,mock,resumed)
    assert sum(resumed.sleeps)==60 and mock.API_calls==1


def test_wall_clock_jump_cannot_shorten_monotonic_wait(factory):
    root,h,_=factory();mock=Mock(root);clock=FakeClock();clock.after_sleep=lambda c:setattr(c,'t',c.t+100000)
    run(root,h,mock,clock);assert sum(clock.sleeps)==60


def test_cancellation_during_wait_spends_no_HTTP(factory):
    root,h,_=factory();mock=Mock(root);clock=FakeClock()
    clock.after_sleep=lambda c:(root/'CANCEL').touch()
    with pytest.raises(RuntimeError,match='cancelled_during'):run(root,h,mock,clock)
    assert mock.API_calls==0 and b.accounting(root)['total']['HTTP_attempts_reserved']==2


def test_uncertain_physical_call_never_repeated(factory):
    root,h,_=factory();mock=Mock(root);mock.fail_physical=True
    with pytest.raises(RuntimeError):run(root,h,mock)
    mock.fail_physical=False
    with pytest.raises(RuntimeError,match='uncertain_physical'):run(root,h,mock)
    assert mock.API_calls==mock.physical_calls==1


@pytest.mark.parametrize('missing',['intent.json','request.json','HTTP_receipt.json','provider_envelope.json','response_raw.bin'])
def test_missing_import_evidence_stops_migration(factory,missing):
    parent=factory.parent();(b.directory(parent,'base',0)/'http_attempts/001'/missing).unlink()
    with pytest.raises((ValueError,FileNotFoundError)):factory(source=parent)
    assert not b.claim_path(parent).exists()


@pytest.mark.parametrize('target',['raw','request','parent','claim','manifest'])
def test_hash_and_ancestry_tampering_detected(factory,target):
    root,h,parent=factory();d=b.directory(root,'base',0)
    p={'raw':d/'http_attempts/001/response_raw.bin','request':d/'request.json','parent':parent/'scene.png',
        'claim':b.claim_path(parent),'manifest':root/'manifest.json'}[target]
    p.write_bytes(p.read_bytes()+b'X')
    with pytest.raises(ValueError):b.verify(root,h)


def test_backoff_proof_shortened_to_zero_rejected(factory):
    root,h,_=factory();mock=Mock(root);run(root,h,mock)
    d=b.directory(root,'base',0);a=d/'http_attempts/002';intent=b.load(a/'intent.json');proof=d/intent['backoff_proof']
    value=b.load(proof);start=b.load(proof.with_name('intent.json'));proof.unlink()
    value.update(elapsed_monotonic_s=0,finished_monotonic=start['started_monotonic']);b.publish(proof,value)
    (a/'intent.json').unlink();intent['backoff_proof_sha256']=b.v.file_hash(proof);b.publish(a/'intent.json',intent)
    with pytest.raises(ValueError,match='minimum_backoff'):b.verify(root,h)


def test_only_one_child_and_parents_stay_byte_identical(factory):
    root,h,parent=factory();before=b.prev.snapshot(parent)
    with pytest.raises(FileExistsError):factory(source=parent)
    mock=Mock(root);run(root,h,mock)
    assert b.prev.snapshot(parent)==before==b.load(root/'manifest.json')['parent_files_sha256']


def test_execution_order_unchanged(factory):
    root,h,_=factory();mock=Mock(root,'rcp')
    with pytest.raises(ValueError,match='Base_g0_first'):run(root,h,mock)
    mock.method='base';run(root,h,mock)
    with pytest.raises(ValueError,match='RCP_g19'):run(root,h,mock,through=1)
    assert mock.API_calls==1


def test_200_HTTP_accounting_cap_with_transport_only_fixtures(factory):
    root,_,_=factory();clock=FakeClock();mock=Mock(root);mock.status=503
    # Exercise actual five-attempt receive/backoff, then clone unscored transport
    # fixtures only. No campaign history/measurement is invented or committed.
    with pytest.raises(RuntimeError):b.receive(root,'base',0,mock,clock)
    b.old.context(root,'rcp',0);mock.method='rcp'
    with pytest.raises(RuntimeError):b.receive(root,'rcp',0,mock,clock)
    template=b.directory(root,'rcp',0)
    for method in b.old.METHODS:
        for g in range(1,20):shutil.copytree(template,b.directory(root,method,g))
    state=b.accounting(root)
    assert state['total']==dict(logical_reserved=40,HTTP_attempts_reserved=200,reserved_slots=160)
    assert all(x['sealed_slots']==0 and x['HTTP_attempts_reserved']==100 for x in state['methods'].values())
    assert mock.API_calls==8  # 3 new Base + 5 RCP; other records are technical copies
    with pytest.raises(RuntimeError,match='five_HTTP'):b.capture(root,'rcp',0,mock,clock)


def test_cli_gates_and_no_real_sleep_or_clock_override(factory):
    cli=runpy.run_path(str(ROOT/'scripts/case2/vlm_v2_benchmark_503_20261110_v3.py'))
    for args in (['run','--root','unread'],['verify','--root','unread','--execute-api']):
        with pytest.raises(SystemExit) as e:cli['main'](args)
        assert e.value.code==2
    root,h,_=factory();mock=Mock(root)
    with pytest.raises(ValueError):b.resume(root,'base',expected_manifest_hash=h,backend=mock)
    with pytest.raises(ValueError,match='mock_production'):b.resume(root,'base',expected_manifest_hash=h,execute=True)
