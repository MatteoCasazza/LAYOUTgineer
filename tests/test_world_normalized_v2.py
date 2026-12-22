import copy,json,math,shutil,sys
from pathlib import Path
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import smoke_world_normalized_v2 as r
from test_world_target_groups_v3 import Client
from google.genai.errors import ClientError,ServerError

@pytest.fixture(scope='module')
def seed(tmp_path_factory):
 from unittest.mock import patch
 from google import genai
 def no(*a,**k):raise AssertionError('No API, physical validator or candidate decoder in preparation')
 root=tmp_path_factory.mktemp('WN2')/'r'
 with patch.object(genai,'Client',no),patch.object(r.protocol.strict.common.decoder,'decode',no),r.no_physics(),r.old.physical.source.previous.prior.previous.frozen.integrity_cache():r.prepare(root,technical=True)
 return root

@pytest.fixture(autouse=True)
def offline(monkeypatch):
 from google import genai
 def no(*a,**k):pytest.fail('real API forbidden')
 monkeypatch.setattr(genai,'Client',no);before=r.source_pins()
 with r.no_physics(),r.old.physical.source.previous.prior.previous.frozen.integrity_cache():yield
 assert r.source_pins()==before

@pytest.fixture
def root(tmp_path,seed):
 dest=tmp_path/'r';shutil.copytree(seed,dest);return dest

def item(x=.4):return dict(kind='exploratory_genes',version=r.protocol.strict.common.decoder.VERSION,genes=[x]*21,order_id=r.protocol.strict.common.decoder.old.inputs()[1]['records'][0]['order_id'])
def response():return dict(exploratory_candidates=[item(.1+i*.1) for i in range(6)])

@pytest.fixture
def fake_decoder(monkeypatch):
 calls=[]
 def process(raw,i,method,best):
  assert method=='rcp' and best is None;r.protocol.strict.parse(raw,i,best);calls.append(copy.deepcopy(raw));g={k:raw[k] for k in ('version','genes','order_id')};c=dict(fake='offline synthetic',slot=i)
  return dict(category='preflight_admitted_not_evaluated',admitted=True,genotype=g,genotype_sha256=r.fp(g),candidate=c,candidate_sha256=r.fp(c),decoded=dict(domain=dict(in_domain=True),preflight=dict(decision='not_excluded')),decoder_calls=1)
 monkeypatch.setattr(r.protocol.strict,'process',process);return calls


def test_new_RCP_text_only_strings_change_and_common_prompt_parity(root):
 d=r.old.directory(root,'rcp',0);f=r.unseal(d/'feedback.json');image=r.read(root/'context/manifest.json');a=r.protocol.prompt('base',image,0,f,scope='smoke');b=(d/'prompt.txt').read_text(encoding='utf-8')
 assert r.protocol.strict.strip_rcp(b)==a and 'All ten XY/yaw poses' not in b
 assert 'UR5e_base, Fanuc_base and assembly_fixture are fixed model inputs' in b
 assert 'Do not prepend base/fixture poses' in b and 'dimensionless' in a and 'NOT world x,y,yaw' in a
 assert 'Only required key exploratory_candidates[6]' in a and 'Start without any supplied source layout' in a
 assert 'This is an evaluation campaign' not in b
 raw=r.protocol.previous.prompt('rcp',image,0,f);oldblock=json.loads(raw.split(r.protocol.strict.START)[1].split(r.protocol.strict.END)[0]);newblock=json.loads(b.split(r.protocol.strict.START)[1].split(r.protocol.strict.END)[0])
 def numbers(v):
  if isinstance(v,(int,float)):return [v]
  if isinstance(v,dict):return [n for x in v.values() for n in numbers(x)]
  if isinstance(v,list):return [n for x in v for n in numbers(x)]
  return []
 assert numbers(oldblock)==numbers(newblock)
 assert newblock['source_capability_profile_version']==oldblock['version'] and newblock['version']!=oldblock['version']


def test_installed_SDK_serializes_gene_bounds_and_count6(root):
 r.verify(root);d=r.old.directory(root,'rcp',0);body=r.read(d/'offline_HTTP_body.json');s=body['generationConfig']['responseSchema'];a=s['properties']['exploratory_candidates']
 assert r.protocol.grouped.SDK_array_bound(a,'minItems')==r.protocol.grouped.SDK_array_bound(a,'maxItems')==6
 assert a['items']['properties']['genes']['items']==dict(type='NUMBER',minimum=0.,maximum=1.)
 assert set(a['items']['required'])=={'kind','version','genes','order_id'}
 assert not r.status(root)['consumed'] and not list(root.rglob('attempt_*')) and r.status(root)['physics']==r.status(root)['IK']==0
 assert r.unseal(root/'manifest.json')['server_schema_evidence'].startswith('Installed SDK accepts')

@pytest.mark.parametrize('index',range(6))
def test_each_historical_RCP_negative_selector_remains_invalid(index):
 p=next(r.old.directory(r.SOURCE,'rcp',0).glob('attempt_*_response.json'));text=r.read(p)['text'];entry=json.loads(text)['exploratory_candidates'][index]
 before=copy.deepcopy(entry)
 with pytest.raises(ValueError,match=r'21_finite_genes_'):r.protocol.strict.parse(entry,index,None)
 audit=r.protocol.gene_audit(entry);assert not audit['all_local_valid'] and not audit['genes'][3]['local_half_open_valid'] and audit['genes'][3]['value']<0
 assert entry==before

@pytest.mark.parametrize('value,valid',[(0.,True),(.5,True),(math.nextafter(1.,0.),True),(1.,False),(-.0001,False),(True,False),('0.5',False)])
def test_unchanged_local_halfopen_no_clamp_or_conversion(value,valid):
 x=item();x['genes'][3]=value;original=copy.deepcopy(x)
 if valid:assert r.protocol.strict.parse(x,0,None)==x
 else:
  with pytest.raises(ValueError):r.protocol.strict.parse(x,0,None)
 a=r.protocol.gene_audit(x);assert a['all_local_valid']==valid and x==original
 if value==1. and type(value)==float:assert a['genes'][3]['server_inclusive_valid'] and not a['genes'][3]['local_half_open_valid']


def test_schema_bounds_only_genes_and_same_contract_in_refinement():
 s=r.protocol.schema(True)
 assert set(s['required'])=={'local_candidates','exploratory_candidates'}
 assert s['properties']['exploratory_candidates']['items']['properties']['genes']['items']['minimum']==0
 assert 'minimum' not in s['properties']['local_candidates']['items']['properties']['dx_m']
 assert r.protocol.strict is r.protocol.previous.strict


def test_valid_fake_batch_decodes_six_then_stops_no_physics(root,fake_decoder):
 c=Client([response()]);s=r.resume(root,execute=True,technical=True,client=c)
 assert s['sealed']==s['consumed']==s['strict_valid_selectors']==s['decoded_candidates']==s['admitted_gates']==6
 assert len(c.calls)==1 and len(fake_decoder)==6 and s['ready_for_new_campaign']
 assert s['physics']==s['IK']==0 and s['M'] is s['A'] is s['J'] is None
 r.resume(root,execute=True,technical=True,client=Client([]));assert len(fake_decoder)==6;r.verify(root)

@pytest.mark.parametrize('code',[400,503,504])
def test_HTTP_errors_terminal_with_only503_retry(root,fake_decoder,code):
 error=lambda:(ServerError if code>=500 else ClientError)(code,{'error':{'message':'offline error'}})
 c=Client([error(),error()] if code==503 else [error()]);s=r.resume(root,execute=True,technical=True,client=c,sleep_fn=lambda _:None)
 assert len(c.calls)==(2 if code==503 else 1) and s['sealed']==s['consumed']==6 and not fake_decoder
 assert all(x['category']=='infrastructure_error' for x in s['rows']) and not s['ready_for_new_campaign']
 r.resume(root,execute=True,technical=True,client=Client([]));assert not fake_decoder


def test_negative_or_one_response_records_gene_audits_without_decode(root,fake_decoder):
 raw=response();raw['exploratory_candidates'][0]['genes'][3]=1.;raw['exploratory_candidates'][1]['genes'][3]=-.33
 s=r.resume(root,execute=True,technical=True,client=Client([raw]));assert not fake_decoder and s['sealed']==6 and s['decoded_candidates']==0
 assert s['rows'][0]['gene_audit']['genes'][3]['server_inclusive_valid'] and not s['rows'][0]['gene_audit']['all_local_valid']
 assert s['rows'][1]['gene_audit']['genes'][3]['value']==-.33 and not s['ready_for_new_campaign']

@pytest.mark.parametrize('stage',['after_response','after_encoding','after_seal'])
def test_crash_resume_preserves_response_encoding_and_journal(root,fake_decoder,stage):
 calls=[]
 def fault(event,i):
  if event==stage and not calls:calls.append(1);raise RuntimeError('injected')
 client=Client([response()])
 with pytest.raises(RuntimeError):r.resume(root,execute=True,technical=True,client=client,fault=fault)
 r.resume(root,execute=True,technical=True,client=Client([]));assert len(client.calls)==1 and len(fake_decoder)==6
 events=[json.loads(x) for x in (root/'journal/progress.jsonl').read_text().splitlines()];assert sorted(e['index'] for e in events if e['kind']=='slot_sealed')==list(range(6));r.verify(root)


def test_uncertain_send_and_encoding_never_repeated(root,fake_decoder):
 c=Client([RuntimeError('uncertain')]);s=r.resume(root,execute=True,technical=True,client=c);assert s['halt'] and s['sealed']==6 and not fake_decoder
 r.resume(root,execute=True,technical=True,client=Client([]));assert len(c.calls)==1


def test_uncertain_decoder_stops_without_second_call(root,fake_decoder):
 def fault(event,i):
  if event=='during_encoding':raise RuntimeError('injected')
 with pytest.raises(RuntimeError):r.resume(root,execute=True,technical=True,client=Client([response()]),fault=fault)
 s=r.resume(root,execute=True,technical=True,client=Client([]));assert s['halt'] and not fake_decoder and not s['ready_for_new_campaign']


def test_partial_or_nonSTOP_never_decodes(root,fake_decoder):
 raw=response();raw['exploratory_candidates'].pop();s=r.resume(root,execute=True,technical=True,client=Client([raw],finish='MAX_TOKENS'))
 assert s['sealed']==6 and not fake_decoder and not s['ready_for_new_campaign']


def test_hash_corruption_is_detected_before_resume(root):
 p=r.old.directory(root,'rcp',0)/'SDK_request.json';p.write_bytes(p.read_bytes()+b' ')
 with pytest.raises(ValueError,match='payload_or_prompt_changed'):r.verify(root)


def test_corrupted_raw_response_rejected_before_recovery(root,fake_decoder):
 def fault(event,i):
  if event=='after_response':raise RuntimeError('injected')
 with pytest.raises(RuntimeError):r.resume(root,execute=True,technical=True,client=Client([response()]),fault=fault)
 p=next(r.old.directory(root,'rcp',0).glob('attempt_*_response.json'));p.write_bytes(p.read_bytes()+b' ')
 with pytest.raises(ValueError,match='raw_response_changed'):r.resume(root,execute=True,technical=True,client=Client([]))
 assert not fake_decoder


def test_no_new_campaign_prepared_and_gene_audits_cover_all_values(root):
 s=r.status(root);assert not s['ready_for_new_campaign']
 assert not (root/'campaign').exists() and not list(root.rglob('evaluation'))
 audit=r.protocol.gene_audit(item());assert [g['index'] for g in audit['genes']]==list(range(21)) and audit['all_local_valid']


@pytest.mark.parametrize('has_best',[False,True])
def test_both_schema_modes_serialize_with_actual_SDK(root,tmp_path,has_best):
 d=tmp_path/'schema_only';d.mkdir();payload=r.read(r.old.directory(root,'rcp',0)/'SDK_request.json');payload['contents'][0]['text']='OFFLINE SCHEMA SERIALIZER ONLY, NO PROPOSALS';payload['config']['responseSchema']=r.protocol.schema(has_best);r.old.atomic_json(d/'SDK_request.json',payload)
 from unittest.mock import patch
 with patch.object(r.old,'model',r.protocol):r.old.offline_body(d)
 actual=r.read(d/'offline_HTTP_body.json')['generationConfig']['responseSchema'];a=actual['properties']['exploratory_candidates']
 assert a['items']['properties']['genes']['items']==dict(type='NUMBER',minimum=0.,maximum=1.)
 assert r.protocol.grouped.SDK_array_bound(a,'maxItems')==(3 if has_best else 6)


def test_nonfinite_genes_are_still_rejected_without_conversion():
 for v in (float('nan'),float('inf'),-float('inf')):
  x=item();x['genes'][0]=v
  with pytest.raises(ValueError):r.protocol.strict.parse(x,0,None)
  audit=r.protocol.gene_audit(x);assert not audit['genes'][0]['finite'] and not audit['all_local_valid']


def test_unknown_invocation_halts_without_any_API(root,fake_decoder):
 p=root/'invocations/unknown';p.mkdir(parents=True);r.api.seal(p/'start.json',dict(started_unix_s=0))
 client=Client([]);s=r.resume(root,execute=True,technical=True,client=client)
 assert s['halt'] and not client.calls and not fake_decoder and not s['ready_for_new_campaign']
