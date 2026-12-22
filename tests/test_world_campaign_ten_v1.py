import copy,hashlib,json,random,shutil,sys
from pathlib import Path
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_campaign_ten_v1 as r
from test_world_target_groups_v3 import Client
from google.genai.errors import ClientError,ServerError

@pytest.fixture(scope='module')
def seed(tmp_path_factory):
 from unittest.mock import patch
 from google import genai
 import pybullet
 def no(*a,**k):raise AssertionError('No real API, validator, IK or candidate decoding in preparation')
 p=tmp_path_factory.mktemp('WC10')/'r'
 with patch.object(genai,'Client',no),patch.object(pybullet,'connect',no),patch.object(r.physical.engine,'native',no),patch.object(r.model.strict.common.decoder,'decode',no),r.physical.source.previous.prior.previous.frozen.integrity_cache():r.prepare(p,technical=True)
 return p

@pytest.fixture(autouse=True)
def offline(monkeypatch):
 from google import genai
 import pybullet
 def no(*a,**k):pytest.fail('real API/IK/validator/physics forbidden')
 monkeypatch.setattr(genai,'Client',no);monkeypatch.setattr(r.physical.engine,'native',no)
 for n in ('connect','loadURDF','calculateInverseKinematics','stepSimulation'):monkeypatch.setattr(pybullet,n,no)
 with r.physical.source.previous.prior.previous.frozen.integrity_cache():yield

@pytest.fixture
def root(tmp_path,seed):
 p=tmp_path/'r';shutil.copytree(seed,p);return p

def explore(x=.4):return dict(kind='exploratory_genes',version=r.ga.common.decoder.VERSION,genes=[x]*21,order_id=r.ga.common.decoder.old.inputs()[1]['records'][0]['order_id'])
def initial():return dict(exploratory_candidates=[explore(.1+i*.1) for i in range(6)])
def mixed():return dict(local_candidates=[dict(kind='world_delta',source='source_P1',dx_m=.01,dy_m=0.,dyaw_rad=0.) for _ in range(3)],exploratory_candidates=[explore(.2+i*.1) for i in range(3)])
def genotype(x=.4):return {k:v for k,v in explore(x).items() if k!='kind'}
def candidate():
 D=r.model.strict.common.decoder
 return D.old.world.decode(dict(layout={n:dict(x=0.,y=0.,yaw=0.) for n in (*D.FIXED,*D.SOURCES)},order_id=genotype()['order_id']))

@pytest.fixture
def fake_decoder(monkeypatch):
 calls=[]
 def decode(g,method,raw_id):
  calls.append(copy.deepcopy(g));return dict(admitted=False,category='empty_free_region',candidate=None,candidate_sha256=None,failure='fake_empty_region')
 def process(raw,i,method,best):
  calls.append(copy.deepcopy(raw));g={k:raw[k] for k in ('version','genes','order_id')} if raw['kind']=='exploratory_genes' else copy.deepcopy(best['selector'])
  return dict(admitted=False,category='empty_free_region',candidate=None,candidate_sha256=None,genotype=g,genotype_sha256=r.fp(g),raw_request=raw,reason='fake_empty_region')
 monkeypatch.setattr(r.model.strict.common.decoder,'decode',decode);monkeypatch.setattr(r.model.strict,'process',process);return calls


def test_prepare_190_zero_imports_initial_prompts_and_real_SDK_mock(root):
 m=r.verify(root);s=r.status(root)
 assert s['planned']==190 and s['consumed']==s['sealed']==0
 assert m['slots']==dict(random=10,ga=60,base=60,rcp=60) and m['generation_seeds']==list(range(307,317))
 assert not m['history_imported'] and m['initial_best'] is m['initial_genotype'] is None
 assert m['GA']['population']==6 and m['GA']['label']=='GA Case1 selection, population 6'
 a=(r.directory(root,'base',0)/'prompt.txt').read_text();b=(r.directory(root,'rcp',0)/'prompt.txt').read_text()
 assert r.model.strict.strip_rcp(b)==a and 'Start without any supplied source layout' in a
 assert 'exploratory_candidates[6]' in a and 'Only required key' in a
 for method in ('base','rcp'):
  d=r.directory(root,method,0);f=r.unseal(d/'feedback.json');assert f['best_cumulative'] is None and f['outcomes']==f['observed_selectors']==[]
  body=r.read(d/'offline_HTTP_body.json');s=body['generationConfig']['responseSchema'];assert list(s['properties'])==['exploratory_candidates']
  assert r.model.grouped.SDK_array_bound(s['properties']['exploratory_candidates'],'minItems')==6
  assert body['generationConfig']['maxOutputTokens']==4096 and body['generationConfig']['seed']==307
 assert not list(root.rglob('attempt_*')) and not list(root.rglob('*checkpoint*'))

@pytest.mark.parametrize('best',[None,{'verified':True}])
def test_ledger_conditional_cardinality_and_no_filling(best):
 raw=initial() if best is None else mixed();l=r.model.ledger(json.dumps(raw),best);assert l['processable'] and len(l['slots'])==6
 if best is None:raw['exploratory_candidates'].pop()
 else:del raw['local_candidates'][0]['dx_m']
 l=r.model.ledger(json.dumps(raw),best);assert not l['processable'] and l['raw_envelope']==raw
 assert not r.model.ledger(json.dumps(initial()),None,finish=['MAX_TOKENS'])['processable']


def test_first_iteration_19_slots_review_and_seeded_algorithms(root,fake_decoder):
 clients={m:Client([initial()]) for m in ('base','rcp')}
 for method in r.METHODS:r.resume(root,method,through=0,execute=True,technical=True,client=clients.get(method))
 s=r.status(root);assert s['consumed']==s['sealed']==19 and len(fake_decoder)==19
 assert sum(v['physical_entries'] for v in s['methods'].values())==0
 assert r.review(root)['review']=='PASS'
 assert all(r.review(root)['checks'].values())
 for method in r.METHODS:r.resume(root,method,through=0,execute=True,technical=True,client=Client([]) if method in clients else None)
 assert len(fake_decoder)==19
 assert all(len(c.calls)==1 for c in clients.values())


def test_no_g1_before_review(root,fake_decoder):
 r.resume(root,'base',through=9,execute=True,technical=True,client=Client([initial()]))
 assert len(r.rows(root,'base'))==6 and not r.directory(root,'base',1).exists()


def test_GA_operators_literal_Case1_without_incomplete_rank():
 parents=[]
 for i in range(6):parents.append(dict(raw_id=f'ga/g0/s{i}',generation=0,genotype=genotype(.1+i*.1),result=dict(method='ga',slot_id=f'ga/g0/s{i}',generation=0,index=i,category='search_inconclusive',complete=False,continuous_replay_PASS=False,J=None,completed_tasks=i)))
 a=r.ga.propose('ga',307,1,0,'ga/g1/s0',parents);b=r.ga.propose('ga',307,1,0,'ga/g1/s0',parents)
 assert a==b and a['operator_trace']['fallback_uniform'] and a['operator_trace']['valid_objectives']==0
 assert a['operator_trace']['selection'] and a['operator_trace']['crossover'] and a['operator_trace']['mutation'] and not a['operator_trace']['elitism']
 altered=copy.deepcopy(parents)
 for p in altered:p['result']['completed_tasks']=1000-p['result']['completed_tasks']
 assert r.ga.propose('ga',307,1,0,'ga/g1/s0',altered)['genotype']==a['genotype']
 population=[dict(raw_id=p['raw_id'],objective=None,record=p) for p in parents]
 rng=r.ga.SelectionRNG(int(hashlib.sha256(f'{r.ga.common.decoder.VERSION}:ga:307:1:ga/g1/s0'.encode()).hexdigest(),16))
 expected=[r.ga._choose_parent(population,rng,3)['raw_id'] for _ in range(2)]
 assert a['parents']==expected

@pytest.mark.parametrize('codes',[(503,200),(503,503),(400,),(504,)])
def test_API_limits_accounting_and_no_repeated_batch(root,fake_decoder,codes):
 values=[initial() if c==200 else (ServerError if c>=500 else ClientError)(c,{'error':{'message':'offline'}}) for c in codes];client=Client(values)
 r.resume(root,'base',through=0,execute=True,technical=True,client=client,sleep_fn=lambda _:None)
 s=r.status(root)['methods']['base'];assert s['consumed']==s['sealed']==6 and len(client.calls)==len(codes)
 r.resume(root,'base',through=0,execute=True,technical=True,client=Client([]));assert len(client.calls)==len(codes)
 if codes[-1]!=200:assert all(x['category']=='infrastructure_error' for x in r.rows(root,'base')) and not fake_decoder


def test_invalid_partial_response_preserves_raw_and_consumes_six(root,fake_decoder):
 raw=initial();raw['exploratory_candidates'].pop();c=Client([raw]);r.resume(root,'rcp',through=0,execute=True,technical=True,client=c)
 assert r.status(root)['methods']['rcp']['consumed']==6 and not fake_decoder
 assert r.unseal(r.directory(root,'rcp',0)/'ledger.json')['raw_envelope']==raw

@pytest.mark.parametrize('stage',['after_response','after_encoding','after_seal'])
def test_crash_resume_no_duplicate_API_or_durable_decoding(root,fake_decoder,stage):
 once=[];c=Client([initial()])
 def fail(event,m,g,i):
  if event==stage and not once:once.append(1);raise RuntimeError('injected')
 with pytest.raises(RuntimeError):r.resume(root,'base',through=0,execute=True,technical=True,client=c,fault=fail)
 r.resume(root,'base',through=0,execute=True,technical=True,client=Client([]))
 assert len(c.calls)==1 and len(fake_decoder)==6 and len(r.rows(root,'base'))==6
 r.verify(root)


def test_uncertain_encoding_halts_without_redecode(root,fake_decoder):
 def fail(event,*args):
  if event=='during_encoding':raise RuntimeError('injected')
 with pytest.raises(RuntimeError):r.resume(root,'base',through=0,execute=True,technical=True,client=Client([initial()]),fault=fail)
 r.resume(root,'base',through=0,execute=True,technical=True,client=Client([]));assert not fake_decoder and r.status(root)['halt']


def test_transport_uncertain_is_never_resent(root,fake_decoder):
 c=Client([RuntimeError('uncertain transport')]);r.resume(root,'base',through=0,execute=True,technical=True,client=c)
 assert r.status(root)['halt'] and len(r.rows(root,'base'))==6
 r.resume(root,'base',through=0,execute=True,technical=True,client=Client([]));assert len(c.calls)==1


def test_unknown_process_wall_halts_without_call(root):
 d=root/'invocations/unknown';d.mkdir(parents=True);r.put(d/'start.json',dict(method='base',started_unix_s=0))
 r.resume(root,'base',through=0,execute=True,technical=True,client=Client([]));assert r.status(root)['halt']


def test_all_N10_without_API_for_algorithms_and_same_seed_resume(root,fake_decoder):
 for method in r.METHODS:r.resume(root,method,through=0,execute=True,technical=True,client=Client([initial()]) if method in ('base','rcp') else None)
 assert r.review(root)['review']=='PASS'
 r.resume(root,'random',execute=True,technical=True);r.resume(root,'ga',execute=True,technical=True)
 assert len(r.rows(root,'random'))==10 and len(r.rows(root,'ga'))==60
 assert all(x['J'] is None for x in r.rows(root,'ga'))
 for method in ('base','rcp'):r.resume(root,method,execute=True,technical=True,client=Client([initial() for _ in range(9)]))
 assert r.status(root)['consumed']==r.status(root)['sealed']==190
 for g in range(1,10):
  trace=r.unseal(r.directory(root,'ga',g,0)/'raw.json')['operator_trace'];assert trace['fallback_uniform'] and trace['population_size']==6


def test_tamper_payload_or_proposal_fails_before_work(root):
 p=r.directory(root,'base',0)/'SDK_request.json';p.write_bytes(p.read_bytes()+b' ')
 with pytest.raises(ValueError,match='context_changed'):r.verify(root)


def test_wall_cap_preserves_unbound_slots(root,fake_decoder):
 d=root/'invocations/old';d.mkdir(parents=True);r.put(d/'start.json',dict(method='random'));r.put(d/'finish.json',dict(wall_s=432000.))
 s=r.resume(root,'ga',through=0,execute=True,technical=True)
 assert s['consumed']==0 and not fake_decoder


def test_own_cumulative_best_only_and_grouped_mode_after_best(root,monkeypatch):
 method='base';output=r.directory(root,method,0,0);output.mkdir();g=genotype();c=candidate();encoded=dict(genotype=g,genotype_sha256=r.fp(g),candidate=c,candidate_sha256=r.fp(c),category='preflight_admitted_not_evaluated');r.put(output/'encoding.json',encoded)
 result=dict(category='complete',complete_cycle_PASS=True,M=100.,A=1.,J=.5*100/r.pilot.model.M0+.5/r.pilot.model.A0)
 r.seal_slot(root,method,0,0,encoded,result,r.time.perf_counter());monkeypatch.setattr(r,'proof',lambda *a:dict(parking_count=3,provenance={}))
 f=r.feedback(root,'base',1);assert f['best_cumulative']['method']=='base' and f['best_cumulative']['selector']==g
 assert r.feedback(root,'rcp',1)['best_cumulative'] is None
 text=r.model.prompt('base',r.read(root/'context/manifest.json'),1,f);assert 'local_candidates[3]' in text and 'Start without any supplied' not in text
 assert r.model.strict.strip_rcp(r.model.prompt('rcp',r.read(root/'context/manifest.json'),1,f))==text
 s=r.model.schema(True);assert set(s['required'])=={'local_candidates','exploratory_candidates'}
 r.context(root,'base',1);body=r.read(r.directory(root,'base',1)/'offline_HTTP_body.json')
 for value in body['generationConfig']['responseSchema']['properties'].values():assert r.model.grouped.SDK_array_bound(value,'minItems')==r.model.grouped.SDK_array_bound(value,'maxItems')==3


def test_physical_wrapper_calls_native_once_and_recovers_without_evaluation(root,monkeypatch):
 d=r.directory(root,'base',0,0);d.mkdir();calls=[]
 def fake_run(child,**kw):
  (child/'session_fake').mkdir();j=r.Journal(child/'session_fake');j.write('fake')
  c=r.read(child/'candidates/0000.json');kw['evaluate'](c,child/'fresh_cp.json',False,j,lambda:False)
  out=child/'0000_fake';out.mkdir();r.put(out/'compact_000.json',dict(metadata={},fields={}))
 monkeypatch.setattr(r,'endpoint_tail',lambda child:dict(audits=[],absent='fake'));monkeypatch.setattr(r.pilot,'run',fake_run);monkeypatch.setattr(r.physical.engine,'extract',lambda child:dict(category='search_inconclusive',complete_cycle_PASS=False,M=None,A=None,J=None))
 def fake(c,cp,resume,j,stop):calls.append(1);assert not resume and not cp.exists();return {},{}
 first=r.physical_once(root,'base',0,0,candidate(),fake);second=r.physical_once(root,'base',0,0,candidate(),lambda *a:pytest.fail('repeat'))
 assert calls==[1] and (d/'physical_started.json').exists() and first['category']==second['category']=='search_inconclusive'


def test_premature_review_is_pending_not_an_immutable_failure(root):
 value=r.review(root);assert value['review']=='PENDING' and not (root/'review.json').exists()


def test_foreign_method_in_feedback_is_refused(root):
 d=r.directory(root,'base',0,0);d.mkdir();r.put(d/'summary.json',dict(method='rcp',slot_id='rcp/g0/s0',generation=0,index=0))
 with pytest.raises(ValueError,match='foreign_feedback'):r.feedback(root,'base',1)


def test_all_six_admitted_duplicates_are_evaluated_independently(root,monkeypatch):
 calls=[]
 def encoded(raw,i,method,best):
  g=genotype();c=candidate();return dict(admitted=True,category='preflight_admitted_not_evaluated',genotype=g,genotype_sha256=r.fp(g),candidate=c,candidate_sha256=r.fp(c))
 def once(root,method,g,i,c,evaluate):
  calls.append(i);r.put(r.directory(root,method,g,i)/'physical_started.json',dict(fake=True));return dict(category='search_inconclusive',complete_cycle_PASS=False,M=None,A=None,J=None)
 monkeypatch.setattr(r.model.strict,'process',encoded);monkeypatch.setattr(r,'physical_once',once)
 r.resume(root,'base',through=0,execute=True,technical=True,client=Client([initial()]))
 assert calls==list(range(6)) and r.status(root)['methods']['base']['physical_entries']==6
 assert all(x['duplicate_of']=='base/g0/s0' for x in r.rows(root,'base')[1:])
 assert all(x['J'] is None for x in r.rows(root,'base'))


def test_saved_best_persists_when_previous_generation_has_no_complete(root,monkeypatch):
 d=r.directory(root,'rcp',0,0);d.mkdir();g=genotype();c=candidate();e=dict(genotype=g,genotype_sha256=r.fp(g),candidate=c,candidate_sha256=r.fp(c),category='complete');r.put(d/'encoding.json',e)
 r.seal_slot(root,'rcp',0,0,e,dict(complete_cycle_PASS=True,M=100.,A=1.,J=.5*100/r.pilot.model.M0+.5/r.pilot.model.A0),r.time.perf_counter())
 monkeypatch.setattr(r,'proof',lambda *a:dict(provenance={}))
 d=r.directory(root,'rcp',1,0);d.mkdir(parents=True);r.put(d/'summary.json',dict(method='rcp',slot_id='rcp/g1/s0',generation=1,index=0,complete=False,J=None))
 f=r.feedback(root,'rcp',2);assert f['best_cumulative']['slot_id']=='rcp/g0/s0' and len(f['outcomes'])==1
 assert f['outcomes'][0]['J'] is None and f['outcomes'][0]['slot_id']=='rcp/g1/s0'


def test_image_manifest_never_supplies_historical_candidate_or_readbacks(root):
 for method in ('base','rcp'):
  text=(r.directory(root,method,0)/'prompt.txt').read_text(encoding='utf-8')
  if method=='rcp':text=r.model.strict.strip_rcp(text)
  context=json.loads(text.split('CONTEXT\n',1)[1].split('\nOWN_FEEDBACK\n',1)[0])
  assert not set(context['image_manifest'])&{'candidate','candidate_sha256','initial_state','body_readbacks','physical_objects','sources','task_frames','base_checks'}
  assert context['image_manifest']['image_sha256']==r.sha(root/'context/scene.png')


def test_no_best_refinement_never_implies_a_supplied_incumbent(root):
 f=r.feedback(root,'base',1);text=r.model.prompt('base',r.read(root/'context/manifest.json'),1,f)
 assert 'No complete incumbent exists' in text and 'verified complete incumbent below' not in text
 assert 'Only required key exploratory_candidates[6]' in text


def test_overflow_outputs_remain_counted_without_decoder_or_replacement(root,fake_decoder):
 value=initial();value['exploratory_candidates'].append(explore())
 r.resume(root,'base',through=0,execute=True,technical=True,client=Client([value]))
 s=r.status(root)['methods']['base'];assert s['consumed']==s['sealed']==6 and s['overflow_proposals_consumed']==1 and not fake_decoder


def test_real_SDK_transport_still_limits_503_to_two_HTTP_attempts(root,fake_decoder):
 import httpx
 from google.genai import types
 calls=[]
 def error(request):calls.append(1);return httpx.Response(503,json={'error':{'code':503,'message':'offline service','status':'UNAVAILABLE'}})
 client=r.transport._SDK_CLIENT(api_key='offline-placeholder-not-a-credential',http_options=types.HttpOptions(retry_options=types.HttpRetryOptions(attempts=1),client_args={'transport':httpx.MockTransport(error)}))
 try:r.resume(root,'base',through=0,execute=True,technical=True,client=client,sleep_fn=lambda _:None)
 finally:client.close()
 assert len(calls)==2 and r.status(root)['methods']['base']['API_attempts']==2 and len(r.rows(root,'base'))==6 and not fake_decoder
