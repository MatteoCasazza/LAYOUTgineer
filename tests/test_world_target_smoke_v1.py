import sys,copy,json,ast,inspect,hashlib,random,math,tempfile
from pathlib import Path
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_target_smoke_v1 as r
from thesis.experiments import ga_case1_selection_v1 as ten
from thesis.optimization.genetic_search import _choose_parent
from test_case2_vlm_three_proposals import Fake
from google.genai.errors import ClientError,ServerError

@pytest.fixture(scope='module')
def context():
 with r.prior.previous.frozen.integrity_cache():return r.origin()

@pytest.fixture(autouse=True)
def offline(monkeypatch,context):
 from google import genai
 import pybullet
 def no(*a,**kw):pytest.fail('real Gemini/IK/physical scene forbidden')
 monkeypatch.setattr(genai,'Client',no)
 for n in ('connect','loadURDF','calculateInverseKinematics','stepSimulation'):monkeypatch.setattr(pybullet,n,no)
 monkeypatch.setattr(r,'snapshot',lambda:{'all_five_roots':'frozen'})
 monkeypatch.setattr(r,'verify_sources',lambda:None)
 monkeypatch.setattr(r,'origin',lambda:copy.deepcopy(context))


def explore(value=.43):
 return dict(kind='exploratory_genes',version=r.model.common.decoder.VERSION,genes=[value]*21,order_id=r.model.common.decoder.old.inputs()[1]['records'][0]['order_id'])

def delta(dx=.01):return dict(kind='world_delta',source='source_P1',dx_m=dx,dy_m=0.,dyaw_rad=0.)
def batch():return dict(candidates=[delta(),delta(0.),delta(),explore(),explore(.44),explore(.45)])

def prepared():
 root=Path(tempfile.mkdtemp(prefix='wt',dir=ROOT/'results/case2'))/'r';r.prepare(root,technical=True);return root

@pytest.fixture
def fake_decoder(monkeypatch,context):
 calls=[];poses={};D=r.model.common.decoder
 def decode(raw,method='random',raw_id=None,caps=None):
  calls.append(copy.deepcopy(raw))
  try:D.parse(raw)
  except (ValueError,TypeError):return dict(category='input_invalid',candidate=None,candidate_sha256=None,admitted=False,failure='invalid_genes',wall_s=.001)
  layout=poses.get(r.model.fingerprint(raw),context['VLM']['base']['incumbent']['decoded_world_selector']['layout'])
  c=D.old.world.decode(dict(layout=layout,order_id=raw['order_id']))
  return dict(raw=raw,category='constructed',candidate=c,candidate_sha256=r.model.fingerprint(c),admitted=True,domain={'in_domain':True},preflight={'decision':'not_excluded'},failure=None,trace=[],wall_s=.001)
 def invert(raw,desired):
  g=copy.deepcopy(raw);g['genes'][0]=(g['genes'][0]+.001)%1.;poses[r.model.fingerprint(g)]=copy.deepcopy(desired)
  return g,decode(g),[{'resource':'source_P1','fake':True}]
 monkeypatch.setattr(D,'decode',decode);monkeypatch.setattr(r.model.inverse,'inverse_layout',invert)
 return calls


def test_inverse_bodies_are_exact_offline_qualified_functions():
 source=ast.parse((ROOT/'scripts/case2/offline_world_inverse_v1.py').read_text())
 target=ast.parse(Path(r.inverse.__file__).read_text())
 for name in ('inverse_point','inverse_layout'):
  a=next(n for n in source.body if isinstance(n,ast.FunctionDef) and n.name==name)
  b=next(n for n in target.body if isinstance(n,ast.FunctionDef) and n.name==name)
  assert ast.dump(a,include_attributes=False)==ast.dump(b,include_attributes=False)


def test_prompt_initial_refinement_schema_and_only_RCP_difference(context):
 a=r.model.Protocol('base');b=r.model.Protocol('rcp');empty=a.feedback([],2)
 assert empty['best_cumulative'] is None and empty['proposal_intents']==['exploratory_genes']*6
 initial=a.prompt({},6,0,empty);assert 'Start without any supplied source layout' in initial
 feedback=context['VLM']['base']['feedback'];base=a.prompt({},6,5,feedback);rcp=b.prompt({},6,5,feedback)
 assert r.model.strip_rcp(rcp)==base and 'Start without any supplied source layout' not in base
 assert 'world_delta' in base and 'gene increments' in base and '21 genes and all22 orders remain free in every slot' not in base
 assert a.schema(6)==b.schema(6) and len(feedback['best_cumulative']['selector']['genes'])==21
 assert feedback['best_cumulative']['method']=='base'

@pytest.mark.parametrize('bad',[{},3,{'kind':'world_delta','source':'source_P8','dx_m':0.,'dy_m':0.,'dyaw_rad':0.},{'kind':'world_delta','source':'source_P1','dx_m':True,'dy_m':0.,'dyaw_rad':0.}])
def test_strict_local_parser(bad,context):
 with pytest.raises((ValueError,TypeError)):r.model.parse(bad,0,context['VLM']['base']['incumbent'])


def test_no_best_all_exploratory_and_no_hidden_local_radius(context):
 assert r.model.parse(explore(),0,None)
 with pytest.raises(ValueError):r.model.parse(delta(),0,None)
 raw=delta(100.)
 assert r.model.parse(raw,0,context['VLM']['base']['incumbent'])==raw
 with pytest.raises(ValueError):r.model.parse(explore(),0,context['VLM']['base']['incumbent'])


def test_local_world_target_and_collateral_measured(fake_decoder,context):
 inc=context['VLM']['rcp']['incumbent'];o=r.model.process(delta(),0,'rcp',inc)
 assert o['target_match'] and o['admitted'] and o['target_errors']['max_XY_m']<1e-12
 assert o['desired_layout']['source_P1']['x']==pytest.approx(inc['decoded_world_selector']['layout']['source_P1']['x']+.01)
 assert o['genotype']['order_id']==inc['selector']['order_id'] and o['decoder_calls']==2
 assert all(o[k] is None for k in ('M','A','J'))
 with pytest.raises(ValueError,match='foreign_incumbent'):r.model.process(delta(),0,'base',inc)


def test_invalid_target_before_inverse_and_numeric_failure(fake_decoder,context,monkeypatch):
 inc=context['VLM']['base']['incumbent'];o=r.model.process(delta(100.),0,'base',inc)
 assert o['category']=='out_of_domain' and not fake_decoder and o['desired_layout']
 def fail(*a,**kw):raise r.model.common.decoder.old.geo.NumericalUnresolved('injected')
 monkeypatch.setattr(r.model.inverse,'inverse_layout',fail)
 o=r.model.process(delta(),0,'base',inc);assert o['category']=='encoding_unresolved' and not o['admitted']
 assert o['reason']['type']=='NumericalUnresolved' and o['M'] is o['J'] is None


def parents(complete):
 result=[]
 for i in range(6):
  g={k:v for k,v in explore(.1+i*.1).items() if k!='kind'}
  result.append(dict(raw_id=i,generation=0,method='ga',genotype=g,result=dict(method='ga',complete=i in complete,continuous_replay_PASS=i in complete,category='complete' if i in complete else 'search_inconclusive',J=1.+i*.01 if i in complete else None)))
 return result

@pytest.mark.parametrize('complete',[set(),{2},{1,3,5}])
def test_GA6_literal_Case1_selection_and_operators(complete,monkeypatch):
 def forbidden(*a,**kw):pytest.fail('incomplete ranking forbidden')
 monkeypatch.setattr(r.model.common.evidence,'evidence_rank',forbidden)
 pop=parents(complete)
 pool=[dict(raw_id=p['raw_id'],objective=p['result']['J']) for p in pop]
 for i in range(6):
  o=r.ga.propose('ga',7,1,i,6+i,pop)
  rng=ten.SelectionRNG(int(hashlib.sha256(f'{r.model.common.decoder.VERSION}:ga:7:1:{6+i}'.encode()).hexdigest(),16))
  expected=[_choose_parent(pool,rng,3)['raw_id'] for _ in range(2)]
  assert o['parents']==expected and o['operator_trace']['label']=='GA Case1 selection, population 6'
  assert o['operator_trace']['crossover'] and o['operator_trace']['mutation'] and not o['operator_trace']['elitism']
  assert o['operator_trace']['fallback_uniform']==(not complete)
  assert o==r.ga.propose('ga',7,1,i,6+i,pop)
 with pytest.raises(ValueError,match='six'):r.ga.propose('ga',7,1,0,6,pop+pop[:4])
 with pytest.raises(ValueError,match='ten'):ten.propose('ga',7,1,0,6,pop)


def test_prepare_zero18_no_API_or_physics_and_frozen_inputs():
 root=prepared();m=r.verify(root);s=r.publish(root)
 assert s['planned']==18 and s['consumed']==s['sealed']==0 and m['maximum_physical_evaluations']==0
 assert m['GA']['population']==6 and m['maximum_decoder_calls']==24 and m['generation_seed']==211
 assert not list(root.rglob('attempt_*')) and not list(root.rglob('checkpoint_v2'))


def test_fake_all18_target_vs_actual_and_resume(fake_decoder):
 root=prepared();clients={m:Fake([batch()]) for m in ('base','rcp')}
 for m in ('base','rcp','ga'):r.resume(root,method=m,execute=True,clients=clients)
 s=r.publish(root);assert s['consumed']==s['sealed']==18 and s['decoder_calls']==24
 assert len(fake_decoder)==24 and all(len(c.calls)==1 for c in clients.values())
 for method in ('base','rcp'):
  rows=s['methods'][method]['rows'];assert rows[0]['target_match'] and rows[2]['duplicate_of']
  assert rows[1]['source_context_duplicate_of']
  for o in rows:assert o['J'] is None and not o['physics_executed']
  assert (root/method/'generation_000/attempt_000_payload.json').exists()
 for m in ('base','rcp','ga'):r.resume(root,method=m,execute=True,clients={m:Fake([])})
 assert len(fake_decoder)==24 and r.review(root)['status']=='PASS'

@pytest.mark.parametrize('stage',['after_response','after_decode','after_summary'])
def test_crash_resume_no_API_decode_duplicates(fake_decoder,stage):
 root=prepared();client=Fake([batch()]);once=[]
 def fault(event,key):
  if event==stage and key==('base' if stage=='after_response' else 'base/0') and not once:once.append(1);raise RuntimeError('injected')
 with pytest.raises(RuntimeError):r.resume(root,method='base',execute=True,clients={'base':client},fault=fault)
 before=len(fake_decoder);r.resume(root,method='base',execute=True,clients={'base':Fake([])})
 assert len(client.calls)==1 and r.publish(root)['methods']['base']['sealed']==6
 expected_new=9 if stage=='after_response' else 7
 assert len(fake_decoder)-before==expected_new
 r.verify(root)


def test_partial_extra_invalid_all_counted(fake_decoder):
 root=prepared();c=Fake([{'candidates':[delta(),delta()]}]);r.resume(root,method='base',execute=True,clients={'base':c})
 state=r.publish(root);assert state['methods']['base']['consumed']==state['methods']['base']['sealed']==6
 assert state['methods']['base']['categories']['input_invalid']==4
 other={'candidates':[delta(),delta(),delta(),explore(),explore(),explore(),explore()]}
 r.resume(root,method='rcp',execute=True,clients={'rcp':Fake([other])})
 assert r.publish(root)['methods']['rcp']['extra_outputs']==1;r.verify(root)
 assert r.model.ledger('{"candidates":[],"unexpected":1}')['error']

@pytest.mark.parametrize('status,count',[(400,1),(503,5)])
def test_HTTP_errors_seal_six_and_do_not_repeat(fake_decoder,status,count):
 root=prepared();exc=(ClientError if status==400 else ServerError)(status,{'error':{'message':'fake'}});c=Fake([exc]*count)
 r.resume(root,method='base',execute=True,clients={'base':c},sleep_fn=lambda _:None)
 assert len(c.calls)==count and r.publish(root)['methods']['base']['categories']=={'infrastructure_error':6}
 r.resume(root,method='base',execute=True,clients={'base':Fake([])});assert not fake_decoder;r.verify(root)


def test_uncertain_invocation_and_tamper_stop(fake_decoder):
 root=prepared();p=root/'invocations/unknown';p.mkdir(parents=True);r.put(p/'start.json',dict(method='base'))
 c=Fake([]);r.resume(root,method='base',execute=True,clients={'base':c});assert not c.calls and r.publish(root)['halt']
 (root/'context/base_prompt.txt').write_text('changed')
 with pytest.raises(ValueError):r.verify(root)


def test_real_RCP_world_roundtrip_matches_offline_qualified_genes(context):
 inc=context['VLM']['rcp']['incumbent'];value=r.model.process(delta(),0,'rcp',inc)
 reference=r.read(ROOT/'results/case2/offline/world_inverse_local_v1_20261028/targets/rcp_source_P1_x_+0.010000.json')
 assert value['genotype']==reference['compensated']['genotype'] and value['target_match'] and value['admitted']
 assert value['target_errors']['max_XY_m']<=.001


def test_nonfinite_inputs_recorded_without_batch_replacement(context):
 raw=delta();raw['dx_m']=float('nan')
 result=r.model.process(raw,0,'base',context['VLM']['base']['incumbent'])
 assert result['category']=='input_invalid' and result['decoder_calls']==0
 assert 'non_JSON_input_repr' in result['raw_request']
 out=r.model.ledger('{"candidates":[{"kind":"world_delta","dx_m":NaN}]}')
 assert len(out['slots'])==6 and out['error'].startswith('nonfinite_json')
 assert all(x['error'] for x in out['slots'])


def test_resume_feedback_keeps_own_best_and_target_observation(fake_decoder,context):
 root=prepared();r.resume(root,method='base',execute=True,clients={'base':Fake([batch()])})
 new=r.publish(root)['methods']['base']['rows'];history=context['VLM']['base']['history']+new
 p=r.model.Protocol('base',history=history,proof=lambda row:r.prior.previous.saved_proof(ROOT/'results/case2/sv2','base',row))
 f=p.feedback(new,2)
 assert f['best_cumulative']['slot_id']==context['VLM']['base']['incumbent']['slot_id']
 assert all(o['world_target_observation'] for o in f['outcomes'])
 assert f['outcomes'][0]['world_target_observation']['target_match'] is True
 assert all(o.get('J') is None for o in f['outcomes'])


@pytest.mark.parametrize('decoded,expected',[
 ({'admitted':True,'category':'constructed'},'preflight_admitted_not_evaluated'),
 ({'admitted':False,'category':'construction_domain_mismatch'},'out_of_domain'),
 ({'admitted':False,'category':'constructed','preflight':{'decision':'certified_unreachable'}},'reachability_rejected'),
 ({'admitted':False,'category':'construction_numeric_unresolved'},'construction_numeric_unresolved'),
 ({'admitted':False,'category':'free_space_empty'},'free_space_empty'),
 ({'admitted':False,'category':'input_invalid'},'input_invalid')])
def test_shared_GA_VLM_gate_category_normalization(decoded,expected):
 assert r.model.decoded_category(decoded)==expected


def test_interruption_during_encoding_blocks_unknown_redecode(fake_decoder):
 root=prepared();c=Fake([batch()])
 def fault(event,key):
  if event=='during_encoding':raise RuntimeError('injected interrupted encode')
 with pytest.raises(RuntimeError):r.resume(root,method='base',execute=True,clients={'base':c},fault=fault)
 assert not fake_decoder and len(c.calls)==1
 r.resume(root,method='base',execute=True,clients={'base':Fake([])})
 s=r.publish(root)
 assert s['halt']['reason']=='uncertain_encoding_no_automatic_redecode'
 assert s['allocated_decoder_calls']==2 and s['methods']['base']['pending']==6 and not fake_decoder
