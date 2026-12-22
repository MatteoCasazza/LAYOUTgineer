import copy,json,shutil,sys
from pathlib import Path
from unittest.mock import patch
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_campaign_20x4_v1 as r
from test_world_campaign_ten_v1 import Client

def initial():
 order=r.model.strict.common.decoder.old.inputs()[1]["records"][0]["order_id"]
 return dict(exploratory_candidates=[dict(kind="exploratory_genes",version=r.model.strict.common.decoder.VERSION,genes=[.1+i*.1]*21,order_id=order) for i in range(4)])
from google.genai.errors import ServerError,ClientError
class Clock:
 def __init__(self):self.value=0.;self.waits=[]
 def __call__(self):return self.value
 def sleep(self,n):self.waits.append(n);self.value+=n

def fail(code):return (ServerError if code>=500 else ClientError)(code,{'error':{'message':'offline service'}})

@pytest.fixture(scope='module')
def seed(tmp_path_factory):
 from google import genai
 def no(*a,**k):raise AssertionError('API, decoding and physics forbidden during preparation')
 p=tmp_path_factory.mktemp('WF20')/'r'
 with patch.object(genai,'Client',no),patch.object(r.model.strict.common.decoder,'decode',no),r.previous.smoke.no_physics(),r.old.physical.source.previous.prior.previous.frozen.integrity_cache():r.prepare(p,technical=True)
 return p

@pytest.fixture(autouse=True)
def offline(monkeypatch):
 from google import genai
 def no(*a,**k):pytest.fail('Real API forbidden')
 monkeypatch.setattr(genai,'Client',no)
 with r.previous.smoke.no_physics(),r.old.physical.source.previous.prior.previous.frozen.integrity_cache():yield

@pytest.fixture
def root(seed,tmp_path):
 p=tmp_path/'r';shutil.copytree(seed,p);return p

@pytest.fixture
def fake(monkeypatch):
 calls=[]
 def process(raw,i,method,best):
  r.model.strict.parse(raw,i,best);calls.append(copy.deepcopy(raw));g={k:raw[k] for k in ('version','genes','order_id')}
  return dict(admitted=False,category='empty_free_region',candidate=None,candidate_sha256=None,genotype=g,genotype_sha256=r.fp(g),raw_request=raw,reason='fake_empty_region')
 monkeypatch.setattr(r.model.strict,'process',process);return calls

def run(root,method='base',client=None,clock=None,**kw):
 clock=clock or Clock();return r.resume(root,method,through=kw.pop('through',0),execute=True,technical=True,client=client,clock=clock,sleep_fn=clock.sleep,**kw)

def test_prepare_fresh_320_and_protocol(root):
 m=r.verify(root);s=r.status(root)
 assert s['consumed']==s['sealed']==0 and m['planned']==320 and m['generation_seed']==1707
 assert m['API_sessions']['backoff_seconds']==[15,30,60,120,180] and m['maximum_HTTP_attempts']==720
 assert m['planning_seed']==7 and not m['history_imported'] and m['initial_best'] is None
 a=(r.old.directory(root,'base',0)/'prompt.txt').read_text(encoding='utf8');b=(r.old.directory(root,'rcp',0)/'prompt.txt').read_text(encoding='utf8');assert r.model.strict.strip_rcp(b)==a
 assert r.review(root)['review']=='PENDING'

def test_503_then_success_same_payload_and_backoff(root,fake):
 clock=Clock();c=Client([fail(503),initial()]);run(root,client=c,clock=clock)
 s=r.status(root);assert s['sealed']==s['consumed']==4 and len(fake)==4 and len(c.calls)==2
 v=s['methods']['base'];assert v['API_attempts']==2 and v['API_sessions']==1 and v['API_backoff_s']==15
 d=r.old.directory(root,'base',0);payloads=list(d.glob('api_sessions/session_*/attempt_*_payload.json'));assert len({r.sha(p) for p in payloads})==1
 r.verify(root)

def test_six503_pause_block_other_methods_resume_success(root,fake):
 clock=Clock();c=Client([fail(503) for _ in range(6)]);run(root,client=c,clock=clock,through=19)
 s=r.status(root);assert s['consumed']==s['sealed']==0 and len(c.calls)==6 and not fake
 assert s['API_state']['state']=='paused_api' and s['pending_unconsumed_API_slots']==4
 assert s['methods']['base']['API_backoff_s']==405 and s['methods']['base']['API_attempts']==6
 assert not r.old.directory(root,'base',1).exists() and not (r.old.directory(root,'base',0)/'reserved.json').exists()
 run(root,'rcp',client=Client([]));run(root,'ga');assert r.status(root)['consumed']==0
 c2=Client([initial()]);run(root,client=c2,clock=clock)
 s=r.status(root);assert s['consumed']==s['sealed']==4 and s['API_state'] is None and len(c2.calls)==1
 assert s['methods']['base']['API_attempts']==7 and s['methods']['base']['API_sessions']==2 and s['methods']['base']['API_backoff_s']==405
 assert not r.old.directory(root,'base',1).exists();r.verify(root)

def test_three_sessions_cap_keeps_pending_no_calls(root,fake):
 for _ in range(3):run(root,client=Client([fail(503) for _ in range(6)]))
 s=r.status(root);assert s['consumed']==s['sealed']==0 and s['API_state']['requires_explicit_decision']
 assert s['methods']['base']['API_attempts']==18 and s['methods']['base']['API_sessions']==3
 c=Client([]);run(root,client=c);assert not c.calls and not fake and r.status(root)['pending_unconsumed_API_slots']==4

@pytest.mark.parametrize('code',[400,504])
def test_400_504_stop_distinct_no_retry(root,fake,code):
 c=Client([fail(code)]);run(root,client=c);s=r.status(root)
 assert len(c.calls)==1 and s['halt']['reason']==f'HTTP{code}_no_retry' and s['consumed']==s['sealed']==4
 assert all(x['category']=='infrastructure_error' for x in r.old.rows(root,'base')) and not fake
 run(root,client=Client([]));assert r.status(root)['methods']['base']['API_attempts']==1

def test_uncertain_send_no_retry(root,fake):
 c=Client([RuntimeError('uncertain transport')]);run(root,client=c)
 assert len(c.calls)==1 and r.status(root)['halt']['reason']=='uncertain_API_no_resend'
 run(root,client=Client([]));assert not fake and r.status(root)['sealed']==4

@pytest.mark.parametrize('stage',['after_raw_response','after_response'])
def test_crash_after_response_never_resends(root,fake,stage):
 c=Client([initial()])
 def api_fault(event):raise RuntimeError('injected after durable raw')
 def fault(event,*a):
  if event==stage:raise RuntimeError('injected after batch')
 with pytest.raises(RuntimeError):run(root,client=c,api_fault=api_fault if stage=='after_raw_response' else None,fault=fault if stage=='after_response' else None)
 run(root,client=Client([]));assert len(c.calls)==1 and len(fake)==4 and r.status(root)['sealed']==4
 assert r.status(root)['methods']['base']['API_sessions']==1;r.verify(root)

def test_cooperative_900s_no_new_send_and_inflight_can_exceed(root,fake):
 clock=Clock()
 class Slow(Client):
  def generate_content(self,**kw):
   clock.value+=500;return super().generate_content(**kw)
 c=Slow([fail(503),fail(503)]);run(root,client=c,clock=clock)
 s=r.status(root);assert len(c.calls)==2 and clock.value>=1000 and s['consumed']==0 and s['API_state']['state']=='paused_api'
 assert r.unseal(r.old.directory(root,'base',0)/'api_sessions/session_000/finish.json')['wall_s']>900

@pytest.mark.parametrize('invalid',['negative','partial','MAX_TOKENS'])
def test_received_invalid_is_consumed_never_regenerated(root,fake,invalid):
 raw=initial()
 if invalid=='negative':raw['exploratory_candidates'][0]['genes'][0]=-1
 elif invalid=='partial':raw['exploratory_candidates'].pop()
 c=Client([raw],finish='MAX_TOKENS' if invalid=='MAX_TOKENS' else 'STOP');run(root,client=c);run(root,client=Client([]))
 assert len(c.calls)==1 and r.status(root)['consumed']==r.status(root)['sealed']==4
 assert not fake

def test_sdk_transport_no_hidden_retry(root,fake):
 import httpx
 from google.genai import types
 count=[]
 def error(request):count.append(1);return httpx.Response(503,json={'error':{'code':503,'message':'offline','status':'UNAVAILABLE'}})
 c=r.old.transport._SDK_CLIENT(api_key='offline-not-a-credential',http_options=types.HttpOptions(retry_options=types.HttpRetryOptions(attempts=1),client_args={'transport':httpx.MockTransport(error)}))
 try:run(root,client=c)
 finally:c.close()
 assert len(count)==6 and r.status(root)['consumed']==0

def test_hash_tamper_caught(root,fake):
 run(root,client=Client([fail(503) for _ in range(6)]));p=next(r.old.directory(root,'base',0).glob('api_sessions/session_*/attempt_*_payload.json'));p.write_text('{}')
 with pytest.raises(ValueError,match='session_payload_changed'):r.verify(root)


def test_schema_validation_error_stops_with_distinct_reason(root,fake):
 from pydantic import BaseModel,ValidationError
 class Required(BaseModel):field:int
 try:Required.model_validate({})
 except ValidationError as e:error=e
 c=Client([error]);run(root,client=c)
 assert len(c.calls)==1 and r.status(root)['halt']['reason']=='schema_error_no_retry' and not fake
 run(root,client=Client([]));assert r.status(root)['sealed']==4


def test_third_session_response_recovered_despite_session_cap(root,fake):
 for _ in range(2):run(root,client=Client([fail(503) for _ in range(6)]))
 c=Client([initial()])
 def crash(event):raise RuntimeError('after durable third-session response')
 with pytest.raises(RuntimeError):run(root,client=c,api_fault=crash)
 assert r.status(root)['API_state']['state']=='response_received_pending_processing'
 run(root,client=Client([]));assert len(c.calls)==1 and len(fake)==4
 assert r.status(root)['sealed']==4 and r.status(root)['methods']['base']['API_sessions']==3


def test_client_setup_error_has_no_send_or_auto_retry(root,fake,monkeypatch):
 from google import genai
 monkeypatch.setenv('GEMINI_API','offline-placeholder')
 def fail_setup(**kw):raise RuntimeError('offline client setup failure')
 monkeypatch.setattr(genai,'Client',fail_setup)
 run(root,client=None)
 s=r.status(root);assert s['halt']['reason']=='client_setup_error_no_send' and s['methods']['base']['API_attempts']==0 and s['sealed']==4
 run(root,client=Client([]));assert not fake
