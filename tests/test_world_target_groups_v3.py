import sys,copy,json,tempfile
from pathlib import Path
import pytest,httpx
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_target_groups_smoke_v3 as r
import test_world_target_smoke_v1 as h
from test_case2_vlm_three_proposals import Fake
from google.genai.errors import ClientError,ServerError
context=h.context;fake_decoder=h.fake_decoder

@pytest.fixture(autouse=True)
def offline(monkeypatch):
 from google import genai
 import pybullet
 def no(*a,**kw):pytest.fail('real API/IK/physics forbidden')
 monkeypatch.setattr(genai,'Client',no)
 for n in ('connect','loadURDF','calculateInverseKinematics','stepSimulation'):monkeypatch.setattr(pybullet,n,no)
 monkeypatch.setattr(r,'snapshot',lambda:{'wt1':'unchanged','wt2':'unchanged'})
 audit=r.source_audit();monkeypatch.setattr(r,'source_audit',lambda:copy.deepcopy(audit))


def grouped():return dict(local_candidates=[h.delta(),h.delta(0.),h.delta()],exploratory_candidates=[h.explore(),h.explore(.44),h.explore(.45)])

class Client(Fake):
 def __init__(self,values,finish='STOP'):super().__init__(values);self.finish=finish
 def generate_content(self,**kw):
  result=super().generate_content(**kw);dump=result.model_dump
  def wrapped(**kw):
   x=dump(**kw);x.update(candidates=[{'finish_reason':self.finish,'content':{'parts':[{'text':result.text}]}}],model_version='fake-recorded',response_id='offline-fake-id');return x
  result.model_dump=wrapped;return result


def prepared():
 root=Path(tempfile.mkdtemp(prefix='w3',dir=ROOT/'results/case2'))/'r';r.prepare(root,technical=True);return root


def test_schema_required_all_types_cardinality_no_union():
 s=r.grouped.schema();assert set(s['required'])==set(r.grouped.GROUPS)
 for group in r.grouped.GROUPS:
  array=s['properties'][group];assert array['minItems']==array['maxItems']==3
  item=array['items'];assert set(item['required'])==set(item['properties'])
 assert len(s['properties']['local_candidates']['items']['required'])==5
 assert len(s['properties']['exploratory_candidates']['items']['required'])==4
 genes=s['properties']['exploratory_candidates']['items']['properties']['genes'];assert genes['minItems']==genes['maxItems']==21
 c=r.grouped.complexity(s);assert c['optional_fields']==0
 assert not set(c['keywords'])&{'anyOf','oneOf','additionalProperties','prefixItems'}
 assert r.grouped.strict.parse is h.r.model.parse and r.grouped.strict.process is h.r.model.process


def test_adapter_exact_3plus3_no_value_change_or_aliasing():
 raw=grouped();before=copy.deepcopy(raw);out=r.grouped.adapt(raw)
 assert out==raw['local_candidates']+raw['exploratory_candidates'] and raw==before
 out[0]['dx_m']=123.;assert raw==before
 raw=grouped();del raw['local_candidates'][0]['dy_m']
 adapted=r.grouped.adapt(raw);assert 'dy_m' not in adapted[0]
 ledger=r.grouped.ledger(json.dumps(raw),{'verified':True});assert not ledger['processable'] and ledger['slots'][0]['error']=='schema_keys:world_delta'

@pytest.mark.parametrize('group,n',[('local_candidates',2),('local_candidates',4),('exploratory_candidates',0),('exploratory_candidates',4)])
def test_cardinality_invalid_never_flattened_or_completed(group,n):
 raw=grouped();entry=raw[group][0];raw[group]=[copy.deepcopy(entry) for _ in range(n)]
 with pytest.raises(ValueError,match='cardinality'):r.grouped.adapt(raw)
 l=r.grouped.ledger(json.dumps(raw),{'verified':True});assert not l['processable'] and l['adapter_output'] is None
 assert l['raw_envelope']==raw and l['received']==n+3
 assert len(l['extra_entries'])==max(0,n-3)


def test_missing_extra_top_type_nonfinite_strict_no_best():
 for raw in ({'local_candidates':[]},{'candidates':[]},dict(grouped(),extra=1),{'local_candidates':None,'exploratory_candidates':[]}):
  with pytest.raises((ValueError,TypeError)):r.grouped.adapt(raw)
  assert not r.grouped.ledger(json.dumps(raw),{'verified':True})['processable']
 assert not r.grouped.ledger('null',{'verified':True})['processable']
 assert r.grouped.ledger('null',{'verified':True})['JSON_received'] is True
 assert not r.grouped.ledger('{"local_candidates":[NaN]}',{'verified':True})['JSON_received']
 assert not r.grouped.ledger(json.dumps(grouped()),None)['processable']


def test_prompt_version_only_interface_changes_and_feedback_frozen():
 old=(r.SOURCE/'context/prompt.txt').read_text(encoding='utf-8');new=r.grouped.prompt_from(old)
 assert 'Do not return candidates.' in new and 'exactly three objects in each' in new
 assert 'All three finite numeric deltas are REQUIRED' in new
 assert new.split('OWN_FEEDBACK\n',1)[1]==old.split('OWN_FEEDBACK\n',1)[1]
 assert not new.startswith(r.grouped.strict.INSTRUCTION)
 assert r.grouped.VERSION in new


def test_prepare_zero6_real_SDK_Mock_body_hashes_and_no_provider():
 root=prepared();m=r.verify(root);s=r.publish(root)
 assert s['planned']==6 and s['consumed']==s['sealed']==s['physics']==0
 assert m['automatic_retries']==0 and m['maximum_HTTP_attempts']==1 and m['cap_output_tokens']==4096
 assert m['maximum_physical_evaluations']==0 and m['maximum_decoder_calls']==9
 body=r.read(root/'offline_HTTP_body.json');cfg=body['generationConfig'];schema=cfg['responseSchema']
 assert cfg['maxOutputTokens']==4096 and cfg['seed']==211 and cfg['temperature']==.8
 for group in r.grouped.GROUPS:
  a=schema['properties'][group];assert r.grouped.SDK_array_bound(a,'minItems')==r.grouped.SDK_array_bound(a,'maxItems')==3
  assert set(a['items']['required'])==set(a['items']['properties'])
 assert 'candidates' not in schema['properties'] and not list(root.rglob('attempt_*_intent.json'))
 assert r.unseal(root/'offline_serialization.json')['real_API_calls']==0


def test_valid_fake_groups_all_six_ordinary_decoder_and_no_retry(fake_decoder):
 root=prepared();c=Client([grouped()]);r.resume(root,execute=True,client=c)
 s=r.publish(root);assert len(c.calls)==1 and s['consumed']==s['sealed']==6
 assert s['received_count']==6 and s['batch_processable'] and not s['stop']
 assert s['decoder_calls']==len(fake_decoder)==9
 assert s['rows'][0]['target_match'] and s['rows'][2]['duplicate_of']
 assert all(x['M'] is x['A'] is x['J'] is None for x in s['rows'])
 payload=r.old.legacy.common.sdk_payload(c.calls[0]);assert payload==r.read(root/'SDK_request.json')
 ledger=r.unseal(root/'base/generation_000/batch_ledger.json')['ledger']
 assert ledger['adapter_output']==grouped()['local_candidates']+grouped()['exploratory_candidates']
 r.resume(root,execute=True,client=Client([]));assert len(fake_decoder)==9;r.verify(root)

@pytest.mark.parametrize('mode',['missing_value','short_group','extra_group','old_envelope','wrong_kind','wrong_gene_length','bad_JSON','MAX_TOKENS'])
def test_incomplete_or_invalid_whole_response_stops_before_any_decoder(fake_decoder,mode):
 root=prepared();raw=grouped();finish='STOP'
 if mode=='missing_value':del raw['local_candidates'][0]['dx_m']
 if mode=='short_group':raw['local_candidates'].pop()
 if mode=='extra_group':raw['local_candidates'].append(h.delta())
 if mode=='old_envelope':raw={'candidates':h.batch()['candidates']}
 if mode=='wrong_kind':raw['local_candidates'][0]['kind']='other'
 if mode=='wrong_gene_length':raw['exploratory_candidates'][1]['genes'].pop()
 if mode=='bad_JSON':raw='{"local_candidates":['
 if mode=='MAX_TOKENS':finish='MAX_TOKENS'
 c=Client([raw],finish=finish);r.resume(root,execute=True,client=c)
 s=r.publish(root);assert len(c.calls)==1 and not fake_decoder
 assert s['consumed']==s['sealed']==6 and s['decoder_calls']==s['allocated_decoder_calls']==0
 assert s['stop'] and not s['batch_processable'] and not list(root.glob('base/slots/*/encoding_start.json'))
 if mode=='missing_value':
  assert s['rows'][0]['category']=='input_invalid' and all(x['category']=='not_processed_batch_rejected' for x in s['rows'][1:])
 if mode=='extra_group':assert s['extra_outputs']==1 and s['received_count']==7
 r.resume(root,execute=True,client=Client([]));assert not fake_decoder;r.verify(root)

@pytest.mark.parametrize('code',[400,503,504,429])
def test_HTTP_first_error_is_terminal_no_automatic_retry(fake_decoder,code):
 root=prepared();exc=(ServerError if code>=500 else ClientError)(code,{'error':{'message':'offline service error'}});c=Client([exc])
 r.resume(root,execute=True,client=c)
 s=r.publish(root);assert len(c.calls)==1 and s['sealed']==6 and not fake_decoder
 assert all(x['category']=='infrastructure_error' for x in s['rows']) and s['stop']
 assert not s['attempts'][0]['uncertain'] and s['API']['attempts']==1
 r.resume(root,execute=True,client=Client([]));assert len(c.calls)==1;r.verify(root)

@pytest.mark.parametrize('stage',['after_raw_response','after_response','after_decode','after_summary'])
def test_crash_resume_no_duplicate_send_or_durable_decode(fake_decoder,stage):
 root=prepared();c=Client([grouped()]);once=[]
 def fail(event):
  if event==stage and not once:once.append(1);raise RuntimeError('injected')
 with pytest.raises(RuntimeError):r.resume(root,execute=True,client=c,fault=fail)
 before=len(fake_decoder);r.resume(root,execute=True,client=Client([]))
 assert len(c.calls)==1 and r.publish(root)['sealed']==6
 assert len(fake_decoder)-before==(9 if stage in ('after_raw_response','after_response') else 7)
 r.verify(root)


def test_unknown_encoding_and_hard_invocation_never_resent(fake_decoder):
 root=prepared();c=Client([grouped()])
 def fail(event):
  if event=='during_encoding':raise RuntimeError('unknown encode')
 with pytest.raises(RuntimeError):r.resume(root,execute=True,client=c,fault=fail)
 r.resume(root,execute=True,client=Client([]));assert r.publish(root)['halt'] and not fake_decoder and len(c.calls)==1
 root=prepared();p=root/'invocations/unknown';p.mkdir(parents=True);r.put(p/'start.json',{'started_unix_s':0.})
 c=Client([]);r.resume(root,execute=True,client=c);assert r.publish(root)['halt'] and not c.calls


def test_unmatched_intent_and_uncertain_transport_never_repeated(fake_decoder):
 root=prepared();d=root/'base/generation_000';r.old.legacy.save(d/'attempt_000_intent.json',{'attempt':0,'request':{'SDK_payload_sha256':r.sha(root/'SDK_request.json')}});(d/'attempt_000_payload.json').write_bytes((root/'SDK_request.json').read_bytes())
 c=Client([]);r.resume(root,execute=True,client=c);assert not c.calls and r.publish(root)['sealed']==6 and r.publish(root)['attempts'][0]['uncertain']
 root=prepared();c=Client([RuntimeError('uncertain delivery')]);r.resume(root,execute=True,client=c)
 s=r.publish(root);assert s['attempts'][0]['uncertain'] and s['sealed']==6
 r.resume(root,execute=True,client=Client([]));assert len(c.calls)==1 and not fake_decoder


def test_HTTP_receipt_hook_and_body_hash_no_auth_leak():
 root=prepared();o=r.transport.HTTPObserver(root);o.attempt=0;o.began=r.time.perf_counter()
 body=(root/'offline_HTTP_body.json').read_bytes()
 with httpx.Client(transport=httpx.MockTransport(lambda request:httpx.Response(200,headers={'x-request-id':'offline-id'},json={})),event_hooks={'response':[o]}) as c:c.post('https://offline.invalid/?key=not-a-real-key',content=body)
 value=r.unseal(root/'base/generation_000/http_000_000.json')
 assert value['status_code']==200 and value['body_matches_offline_serialization'] and 'not-a-real-key' not in json.dumps(value)
 r.verify(root)


def test_tamper_detected_and_real_SDK_503_one_HTTP_call():
 root=prepared();(root/'SDK_request.json').write_text('{}')
 with pytest.raises(ValueError):r.verify(root)
 from google.genai import types
 calls=[]
 def response(request):calls.append(1);return httpx.Response(503,json={'error':{'code':503,'status':'UNAVAILABLE','message':'offline fixture'}})
 client=r.transport._SDK_CLIENT(api_key='offline-placeholder',http_options=types.HttpOptions(retry_options=types.HttpRetryOptions(attempts=1),client_args={'transport':httpx.MockTransport(response)}))
 try:
  with pytest.raises(ServerError):client.models.generate_content(model='gemini-3.1-flash-lite',contents='offline')
 finally:client.close()
 assert len(calls)==1


def test_SDK_bound_aliases_are_equal_not_removed():
 assert r.grouped.SDK_array_bound({'min_items':3},'minItems')==3
 assert r.grouped.SDK_array_bound({'minItems':3},'minItems')==3
 with pytest.raises(ValueError):r.grouped.SDK_array_bound({'minItems':3,'min_items':2},'minItems')
 with pytest.raises(ValueError):r.grouped.SDK_array_bound({},'minItems')


def test_raw_response_corruption_detected_before_resume(fake_decoder):
 root=prepared();c=Client([grouped()])
 def fault(stage):
  if stage=='after_raw_response':raise RuntimeError('injected')
 with pytest.raises(RuntimeError):r.resume(root,execute=True,client=c,fault=fault)
 p=root/'base/generation_000/attempt_000_response.json';p.write_bytes(p.read_bytes()+b' ')
 with pytest.raises(ValueError,match='API_raw_event_binding'):r.resume(root,execute=True,client=Client([]))
 assert len(c.calls)==1 and not fake_decoder
