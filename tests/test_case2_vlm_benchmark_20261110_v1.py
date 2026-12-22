"""Technical mock qualification; no synthetic observation is a benchmark row."""
import builtins
import ast
import copy
import json
import shutil
import socket
import sys
import uuid
from types import SimpleNamespace
from dataclasses import asdict
from pathlib import Path

import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
from thesis.experiments import case2_vlm_benchmark_20261110_v1 as b
v=b.v


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    original=builtins.__import__
    def guarded(name,*a,**kw):
        if name=='pybullet' or name.startswith(('pybullet.','google.genai')):
            raise AssertionError('live physics and API SDK prohibited')
        return original(name,*a,**kw)
    def no(*a,**kw):raise AssertionError('network prohibited')
    monkeypatch.setattr(builtins,'__import__',guarded)
    monkeypatch.setattr(socket.socket,'connect',no)
    monkeypatch.setattr(socket,'create_connection',no)
    for name in b.transport.CREDENTIAL_NAMES:monkeypatch.delenv(name,raising=False)


@pytest.fixture
def factory():
    paths=[]
    def create(technical=True):
        p=ROOT/'artifacts'/('case2_vlm_v2_benchmark_pytest_'+uuid.uuid4().hex)
        paths.append(p); b.prepare(p,technical=technical)
        return p,v.file_hash(p/'manifest.json')
    yield create
    for p in paths:
        assert p.resolve().parent==(ROOT/'artifacts').resolve() and p.name.startswith('case2_vlm_v2_benchmark_pytest_')
        if p.exists():shutil.rmtree(p)


def response(plan,incumbent=None):
    out={}
    for slot in plan['slots']:
        raw=dict(proposal_id=slot['proposal_id'],kind=slot['kind'])
        if slot['kind']=='geometry_local':raw.update(source='source_P2',dx_m=0.,dy_m=0.,dyaw_rad=0.)
        else:raw.update(version=v.DECODER_VERSION,genes=copy.deepcopy(incumbent['genotype']['genes']) if slot['kind']=='order_local' else [.2]*21,
            order_id=slot['assigned_order_id'])
        out['slot_'+str(slot['index'])]=raw
    return out


class MockBackend:
    """Artificial transport/physics fixture, always inside a technical-only root."""
    def __init__(self,root,method='base'):
        self.root=root;self.method=method;self.API_calls=0;self.physical_calls=0;self.proofs=0
        self.status=200;self.finish='STOP';self.malformed=False;self.partial=False;self.fail_physical=False;self.fail_proof=False
    def api_preflight(self):pass
    def physical_preflight(self):pass
    def sanitize_raw(self,raw):return raw
    def send(self,request):
        self.API_calls+=1;g=request['generationConfig']['seed']-b.SEED
        d=b.directory(self.root,self.method,g)
        text=v.canonical(response(b.load(d/'plan.json'),b.load(d/'incumbent.json')))
        if self.malformed:text='{"slot_0":{}}'
        return self.status,json.dumps(dict(modelVersion='OFFLINE_MOCK_NOT_A_MEASUREMENT',
            candidates=[dict(finishReason=self.finish,content=dict(parts=[dict(text=text)]))],
            usageMetadata=dict(promptTokenCount=10,candidatesTokenCount=5,totalTokenCount=15))).encode()
    def decode(self,slot,incumbent,method,bundle):
        raw=slot['raw']
        if slot['kind']=='geometry_local':
            genotype=copy.deepcopy(incumbent['genotype']);layout=copy.deepcopy(incumbent['selector']['layout'])
        else:
            genotype={k:copy.deepcopy(raw[k]) for k in ('version','genes','order_id')}
            layout=copy.deepcopy(bundle['context']['decoder']['fixed_reference']['poses'])
            layout.update({name:dict(x=.1+i*.02,y=.1,yaw=0.) for i,name in enumerate(v.SOURCES)})
        cat=bundle['context']['schedule_catalog']
        schedule=next(r['schedule'] for r in cat['records'] if r['order_id']==genotype['order_id'])
        candidate=dict(schema='case2_cycle_candidate_v2',layout=layout,allocation=cat['allocation'],schedule=schedule)
        return dict(genotype=genotype,candidate=candidate,candidate_sha256=v.digest(candidate),admitted=True,category='preflight_admitted_not_evaluated')
    def evaluate(self,root,method,g,i,candidate):
        self.physical_calls+=1
        if self.fail_physical:raise RuntimeError('uncertain mock operation')
        if self.partial:return dict(category='search_inconclusive',complete_cycle_PASS=False,M=999,A=999,J=999,
            first_stop=dict(task='P3'),endpoint_generation=dict(audits=[]))
        M=7.;A=1.;J=.5*M/88.982300522+.5*A/1.286034758
        return dict(category='complete',complete_cycle_PASS=True,M=M,A=A,J=J,completed_action_ids=['P'+str(i) for i in range(1,8)])
    def proof_and_actions(self,root,row):
        self.proofs+=1
        if self.fail_proof:raise ValueError('mock proof interrupted')
        return [dict(kind='task',id='P'+str(i),status='pass',duration_s=1.) for i in range(1,8)]


def run(root,h,backend,through=0,**kw):
    return b.resume(root,backend.method,expected_manifest_hash=h,execute=True,through=through,backend=backend,**kw)


def test_prepare_contract_and_exclusive_output(factory):
    root,h=factory();_,m=b.verify(root,h)
    assert m['planned_slots']==160 and m['maximum_API_requests']==40 and m['slots_per_method']==80
    assert m['physical_budget_s']==[120,600,1800] and m['technical_fake_only']
    assert m['generation_seeds']==list(range(1707,1727))
    with pytest.raises(FileExistsError):b.prepare(root,technical=True)
    assert not (root/'base').exists() and not (root/'rcp').exists()


@pytest.mark.parametrize('flag',list(v.Ablations.__dataclass_fields__))
def test_all_six_existing_features_are_explicitly_enabled(flag):
    assert asdict(b.FLAGS)[flag] is True


def test_prompt_parity_and_compactness(factory):
    root,_=factory();b.context(root,'base',0);b.context(root,'rcp',0)
    a=(b.directory(root,'base',0)/'prompt.txt').read_text();c=(b.directory(root,'rcp',0)/'prompt.txt').read_text()
    assert v.strip_rcp(c)==a and 'MINIMIZE J' in a and 'computational wall time' in a
    assert 'compact decoded source' in a and 'not new physical gates' in a
    assert 'only source XY/yaw vary' in c
    assert b.load(b.directory(root,'base',0)/'schema.json')==b.load(b.directory(root,'rcp',0)/'schema.json')
    assert b.load(b.directory(root,'base',0)/'request.json')['generationConfig']==b.load(b.directory(root,'rcp',0)/'request.json')['generationConfig']


def test_full_20x4_both_methods_and_repeated_run_is_noop(factory):
    root,h=factory();mock=MockBackend(root)
    for method in b.METHODS:
        mock.method=method
        assert run(root,h,mock,19)['sealed']==80
        assert run(root,h,mock,19)['sealed']==80
        rows=b.history(root,method)
        assert len(rows)==80 and all(r['technical_fake_only'] for r in rows)
    assert mock.API_calls==40 and mock.physical_calls==160 and mock.proofs==160
    assert all(b.load(b.directory(root,'base',g)/'context.json')['prompt_parity_PASS'] for g in range(20))


def test_feedback_own_history_timing_and_slot_order_local(factory):
    root,h=factory();mock=MockBackend(root);run(root,h,mock)
    b.context(root,'base',1);d=b.directory(root,'base',1)
    plan=b.load(d/'plan.json');fb=b.load(d/'feedback.json');inc=b.load(d/'incumbent.json')
    assert [s['kind'] for s in plan['slots']]==['geometry_local','order_local','geometry_exploratory','joint_exploratory']
    assert fb['history_counts']['proposals']==4 and fb['best_cumulative']['timing']['task_total_s']==7
    assert not (root/'rcp').exists() and all(r['slot_id'].startswith('base/') for r in fb['outcomes'])
    ledger=v.consume_response(v.canonical(response(plan,inc)),plan,inc,b.load(root/'context.json'))
    assert ledger['processable'] and ledger['slots'][1]['raw']['genes']==inc['genotype']['genes']
    assert ledger['slots'][1]['assigned_order_id']!=inc['genotype']['order_id']
    assert fb['best_cumulative']['J_components']['M']+fb['best_cumulative']['J_components']['A']==pytest.approx(inc['J'])
    assert 'best' not in fb and 'raw_previous_outcomes' not in fb


@pytest.mark.parametrize('change',['missing','extra','identity','gene_one','NaN','wrong_order'])
def test_invalid_batch_consumes_four_without_replacement(factory,change):
    root,_=factory();b.context(root,'base',0);d=b.directory(root,'base',0)
    plan=b.load(d/'plan.json');value=response(plan)
    if change=='missing':del value['slot_3']
    elif change=='extra':value['slot_4']=value['slot_0']
    elif change=='identity':value['slot_0']['proposal_id']='wrong'
    elif change=='gene_one':value['slot_0']['genes'][0]=1
    elif change=='NaN':value['slot_0']['genes'][0]=float('nan')
    elif change=='wrong_order':value['slot_0']['order_id']='unknown'
    ledger=v.consume_response(json.dumps(value),plan,None,b.load(root/'context.json'))
    assert not ledger['processable'] and ledger['consumed_slots']==4 and ledger['replacements']==ledger['regenerations']==0


def test_parser_invalid_still_seals_exactly_four_and_no_physics(factory):
    root,h=factory();mock=MockBackend(root);mock.malformed=True
    assert run(root,h,mock)['sealed']==4
    assert mock.API_calls==1 and mock.physical_calls==0
    assert all(r['category']=='input_invalid' and r['J'] is None for r in b.history(root,'base'))


@pytest.mark.parametrize('status',[400,503])
def test_HTTP_errors_stop_and_never_resend(factory,status):
    root,h=factory();mock=MockBackend(root);mock.status=status
    with pytest.raises(RuntimeError):run(root,h,mock)
    with pytest.raises(RuntimeError,match='no_resend'):run(root,h,mock)
    assert mock.API_calls==1 and mock.physical_calls==0
    assert (b.directory(root,'base',0)/'response_raw.bin').exists()


def test_API_uncertain_no_retry(factory):
    root,h=factory();mock=MockBackend(root)
    def fail(request):mock.API_calls+=1;raise RuntimeError('mock transport failed')
    mock.send=fail
    with pytest.raises(RuntimeError):run(root,h,mock)
    with pytest.raises(RuntimeError,match='no_resend'):run(root,h,mock)
    assert mock.API_calls==1


def test_finish_cap_stop_without_replacement(factory):
    root,h=factory();mock=MockBackend(root);mock.finish='MAX_TOKENS'
    with pytest.raises(RuntimeError):run(root,h,mock)
    assert mock.API_calls==1 and mock.physical_calls==0


@pytest.mark.parametrize('event',['after_response','after_summary'])
def test_restart_durable_boundary_without_duplicate_API_or_physics(factory,event):
    root,h=factory();mock=MockBackend(root)
    def fault(stage,g,i):
        if stage==event:raise RuntimeError('mock interruption')
    with pytest.raises(RuntimeError):run(root,h,mock,fault=fault)
    assert run(root,h,mock)['sealed']==4 and mock.API_calls==1 and mock.physical_calls==4


def test_uncertain_physical_intent_blocks_restart(factory):
    root,h=factory();mock=MockBackend(root);mock.fail_physical=True
    with pytest.raises(RuntimeError):run(root,h,mock)
    mock.fail_physical=False
    with pytest.raises(RuntimeError,match='uncertain_physical'):run(root,h,mock)
    assert mock.API_calls==mock.physical_calls==1


def test_durable_result_can_commit_after_proof_failure_without_physical_repeat(factory):
    root,h=factory();mock=MockBackend(root);mock.fail_proof=True
    with pytest.raises(ValueError):run(root,h,mock)
    assert mock.physical_calls==1
    mock.fail_proof=False
    assert run(root,h,mock)['sealed']==4 and mock.physical_calls==4 and mock.API_calls==1


def test_incomplete_fitness_null_and_diagnostics_forwarded(factory):
    root,h=factory();mock=MockBackend(root);mock.partial=True;run(root,h,mock)
    assert all(r['J'] is r['M'] is r['A'] is None for r in b.history(root,'base'))
    b.context(root,'base',1);fb=b.load(b.directory(root,'base',1)/'feedback.json')
    assert fb['best_cumulative'] is None and fb['outcomes'][0]['first_stop']['task']=='P3'
    assert fb['outcomes'][0]['physical_diagnostics']['endpoint_generation']==dict(audits=[])


def test_duplicates_keep_budget_and_are_evaluated(factory):
    root,h=factory();mock=MockBackend(root);run(root,h,mock,1)
    rows=b.history(root,'base')
    assert rows[4]['duplicate_of']==rows[0]['slot_id'] and mock.physical_calls==8 and mock.API_calls==2


@pytest.mark.parametrize('target',['prompt','response','encoding','summary','manifest'])
def test_integrity_mutation_is_detected(factory,target):
    root,h=factory();mock=MockBackend(root);run(root,h,mock)
    d=b.directory(root,'base',0)
    p={'prompt':d/'prompt.txt','response':d/'response_raw.bin','encoding':b.directory(root,'base',0,0)/'encoding.json',
       'summary':b.directory(root,'base',0,0)/'summary.json','manifest':root/'manifest.json'}[target]
    p.write_bytes(p.read_bytes()+b' ')
    if target=='manifest':
        with pytest.raises(ValueError):b.verify(root,h)
    elif target=='prompt':
        with pytest.raises(ValueError):b.context(root,'base',0)
    elif target=='response':
        with pytest.raises(ValueError):b.receive(root,'base',0,mock)
    elif target=='encoding':
        with pytest.raises(ValueError):b.history(root,'base')
    else:
        # Whitespace preserves JSON semantics but pinned historical row file must be bound by checkpoint.
        p.write_text('{"payload":{},"sha256":"invalid"}')
        with pytest.raises(ValueError):b.history(root,'base')


def test_no_execution_or_mock_in_production_without_gate(factory):
    root,h=factory();mock=MockBackend(root)
    with pytest.raises(ValueError):b.resume(root,'base',expected_manifest_hash=h,backend=mock)
    with pytest.raises(ValueError):b.resume(root,'base',expected_manifest_hash=None,execute=True,backend=mock)
    prod,ph=factory(technical=False)
    with pytest.raises(ValueError,match='mock_production'):b.resume(prod,'base',expected_manifest_hash=ph,execute=True,backend=MockBackend(prod))
    with pytest.raises(FileNotFoundError):b.resume(prod,'base',expected_manifest_hash=ph,execute=True)


def test_credential_missing_and_secret_echo_never_saved(factory,monkeypatch):
    root,_=factory();native=b.NativeBackend(root)
    with pytest.raises(ValueError,match='GEMINI_API'):native.api_preflight()
    placeholder='OFFLINE_CREDENTIAL_FIXTURE_NOT_REAL'
    monkeypatch.setenv('GEMINI_API',placeholder)
    with pytest.raises(RuntimeError):native.sanitize_raw(json.dumps({'echo':placeholder}).encode())
    assert not (root/'base').exists()


def test_balanced_orders_deterministic_all_22_covered():
    bundle=v.load_bundle()
    def sequence():
        counts=None;out=[]
        for g in range(20):
            plan=v.make_plan(bundle,b.FLAGS,g,b.SEED,counts=counts);counts=plan['order_counts_after']
            out.extend(s['assigned_order_id'] for s in plan['slots'])
        return out,counts
    a,counts=sequence();assert sequence()==(a,counts)
    assert len(set(a))==22 and max(counts.values())-min(counts.values())<=1


def test_cross_method_history_rejected(factory):
    root,h=factory();mock=MockBackend(root);run(root,h,mock)
    row=b.history(root,'base')[0]
    with pytest.raises(ValueError,match='own_method'):v.make_feedback([row],'rcp',b.load(root/'context.json'),b.FLAGS)


def test_lock_prevents_concurrent_run(factory):
    root,_=factory()
    with b.exclusive(root):
        with pytest.raises(OSError):
            with b.exclusive(root):pytest.fail('concurrent lock acquired')


def test_real_unchanged_decoder_order_only_pose_identity_without_PyBullet():
    # Historical evidence is a read-only decoder test input, never campaign initialization.
    observed,_,_=b.io.historical_best('base');bundle=v.load_bundle()
    plan=v.make_plan(bundle,b.FLAGS,observed['generation']+1,b.SEED,observed)
    ledger=v.consume_response(v.canonical(response(plan,observed)),plan,observed,bundle)
    decoded=v.decode_slot(ledger['slots'][1],observed,'base',bundle)['historical_result']
    assert decoded['genotype']['genes']==observed['genotype']['genes']
    assert decoded['candidate']['layout']==observed['selector']['layout']
    assert decoded['genotype']['order_id']!=observed['genotype']['order_id']
    assert 'pybullet' not in sys.modules and not any(n.startswith('google.genai') for n in sys.modules)


def test_qualification_rejects_unrelated_or_failed_suite(factory,tmp_path):
    root,_=factory();p=tmp_path/'wrong.xml';p.write_text('<testsuites><testsuite tests="1"><testcase classname="wrong"/></testsuite></testsuites>')
    with pytest.raises(ValueError):b.qualify(root,p)


@pytest.mark.parametrize('mismatch',[None,'physical_inputs','validator','normalization','SDK'])
def test_native_preflight_contract_with_mock_import_only(factory,monkeypatch,mismatch):
    root,_=factory();baseline=b.load(ROOT/'results/case2/wn10s3/manifest.json')
    inputs=copy.deepcopy(baseline['physical_inputs']);validator=copy.deepcopy(baseline['validator'])
    if mismatch=='physical_inputs':inputs['offline_test_only']='mismatch'
    if mismatch=='validator':validator['offline_test_only']='mismatch'
    original=SimpleNamespace(fp=v.digest,unseal=b.load,
        physical=SimpleNamespace(physical_inputs=lambda:inputs),
        pilot=SimpleNamespace(validator_contract=lambda:validator,
            model=SimpleNamespace(M0=1 if mismatch=='normalization' else 88.982300522,A0=1.286034758)))
    monkeypatch.setitem(sys.modules,'world_campaign_20x4_core_v1',original)
    native=b.NativeBackend(root)
    monkeypatch.setattr(native,'resources',lambda:None)
    version=b.load(root/'manifest.json')['SDK_version']
    monkeypatch.setattr(b.importlib.metadata,'version',lambda name:'wrong' if mismatch=='SDK' else version)
    if mismatch:
        with pytest.raises(ValueError):native.physical_preflight()
    else:
        native.physical_preflight();assert native.original is original
    assert not (root/'base').exists()


def test_native_backend_delegates_one_cold_call_to_unchanged_function(factory,monkeypatch):
    root,_=factory();calls=[];native=b.NativeBackend(root)
    def physical_once(*args):calls.append(args);return {'category':'mock_only'}
    native.original=SimpleNamespace(physical_once=physical_once)
    monkeypatch.setattr(native,'physical_preflight',lambda:None)
    candidate={'offline_fixture_only':True}
    assert native.evaluate(root,'rcp',3,2,candidate)=={'category':'mock_only'}
    assert calls==[(root,'rcp',3,2,candidate)]


@pytest.mark.parametrize('violation',[None,'replay','scene','actions','inventory','tools','checkpoint','J','validation'])
def test_unchanged_native_scorer_replay_and_metric_contract_without_engine_import(violation):
    # Compile only the original pure score function, not evaluator modules.
    path=ROOT/'scripts/case2/evaluate_rcp_card_v4_slot4_v1.py'
    node=next(n for n in ast.parse(path.read_text()).body if isinstance(n,ast.FunctionDef) and n.name=='score')
    class Policy:
        def compile(self,candidate):return candidate,[],[]
    ns=dict(pilot=SimpleNamespace(model=SimpleNamespace(M0=88.982300522,A0=1.286034758)),HandoffHomePolicy=Policy)
    exec(compile(ast.Module(body=[node],type_ignores=[]),str(path),'exec'),ns)
    actions=[dict(id='P'+str(i),status='pass') for i in range(1,8)]
    state=dict(time_s=7.,inventory={'P'+str(i):'installed_goal' for i in range(8)},
        robots={n:dict(holding=None,tool_closed=False) for n in ('UR5e','Fanuc')})
    J=.5*7/88.982300522+.5/1.286034758
    result=dict(evaluation_status='pass',simulation_complete=True,validation_complete=True,
        continuous_replay=dict(status='pass',scene_count=1,state=state),
        input_candidate=dict(schedule=dict(actions=actions)),actions=copy.deepcopy(actions),
        checkpoint=dict(next_action_index=7),M=7.,A=1.,J=J)
    if violation=='replay':result['continuous_replay']['status']='fail'
    elif violation=='scene':result['continuous_replay']['scene_count']=2
    elif violation=='actions':result['actions'][0]['status']='fail'
    elif violation=='inventory':state['inventory']['P7']='at_source'
    elif violation=='tools':state['robots']['Fanuc']['holding']='P7'
    elif violation=='checkpoint':result['checkpoint']['next_action_index']=6
    elif violation=='J':result['J']+=.1
    elif violation=='validation':result['validation_complete']=False
    if violation=='validation':assert ns['score'](result,1.) is None
    elif violation:
        with pytest.raises(ValueError):ns['score'](result,1.)
    else:assert ns['score'](result,1.)==J


def test_failure_logs_only_type_not_exception_value(factory):
    root,h=factory();mock=MockBackend(root)
    def failed_send(request):raise RuntimeError('offline-secret-placeholder-not-a-real-key')
    mock.send=failed_send
    with pytest.raises(RuntimeError):run(root,h,mock)
    logs=list((root/'events').glob('*.json'))
    assert len(logs)==1 and b.load(logs[0])['exception_value_retained'] is False
    assert b'offline-secret-placeholder' not in logs[0].read_bytes()
