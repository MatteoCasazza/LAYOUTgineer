"""Offline Gemini image/schema/counting/crash/compact/resume qualification."""
import copy,json,sys
from pathlib import Path
from types import SimpleNamespace
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/"scripts/case2"))
import vlm_three_proposals_v1 as runner
from thesis.experiments import case2_vlm_protocol_v1 as protocol
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from journal_windows_v2 import atomic_json
from compact_export_v2 import reconstruct
from test_case2_pilot_v1 import fake_eval,canonical_nominal

@pytest.fixture(autouse=True)
def offline(monkeypatch):
 import pybullet
 monkeypatch.setattr(pybullet,"connect",lambda *a,**k:pytest.fail("No physical scene in fake-client tests"))
 from google import genai
 monkeypatch.setattr(genai,"Client",lambda *a,**k:pytest.fail("No real Gemini in tests"))

class Fake:
 def __init__(self,values):self.values=values;self.calls=[];self.models=self
 def generate_content(self,**kw):
  self.calls.append(kw);value=self.values[len(self.calls)-1]
  if isinstance(value,BaseException):raise value
  text=value if isinstance(value,str) else json.dumps(value)
  class Response:
   parsed=None
   def model_dump(self,**kwargs):return {"text":self.text,"usage_metadata":{"prompt_token_count":101,"candidates_token_count":51},"model_version":"fake-recorded"}
  response=Response();response.text=text;return response

@pytest.fixture
def prepared(tmp_path):
 # Only an offline synthetic image fixture; real runner uses the actual render.
 from PIL import Image
 import io,hashlib
 stream=io.BytesIO();Image.new("RGB",(8,8),"white").save(stream,format="PNG");image=tmp_path/"scene.png";image.write_bytes(stream.getvalue())
 manifest={"image_sha256":hashlib.sha256(image.read_bytes()).hexdigest(),"repeat_capture_identical":True,"physical_markers_added":False,"annotation_mode":"none","render_version":"fake_offline_v1","cameras":[]}
 manifest["manifest_sha256"]=fingerprint(manifest);atomic_json(tmp_path/"image.json",manifest)
 root=tmp_path/"vlm";runner.prepare(root,image,tmp_path/"image.json");return root

def test_image_schema_three_proposals_compact_checkpoint_and_completed_resume(prepared):
 fake=Fake([canonical_nominal() for _ in range(3)])
 rows=runner.run(prepared,client=fake,evaluate=fake_eval)
 assert len(rows)==len(fake.calls)==3 and all(r["complete"] for r in rows)
 assert [c["config"].seed for c in fake.calls]==[7,8,9]
 for call in fake.calls:
  assert call["model"]==protocol.settings()["model"] and call["config"].temperature==.8
  assert call["contents"][1].inline_data.data==(prepared/"context/scene.png").read_bytes()
  assert call["contents"][1].inline_data.mime_type=="image/png"
  assert call["config"].response_schema is not None
 for i in range(3):
  receipt=runner.read(prepared/f"proposal_{i:03d}/proposal.json")
  assert receipt["candidate"]==canonical_nominal() and receipt["raw_response_sha256"]
  cp=next((prepared/f"proposal_{i:03d}").rglob("checkpoint_v2/manifest.json"));assert runner.read(cp)["payload"]["next_action_index"]==10
  compact=next((prepared/f"proposal_{i:03d}").rglob("compact_000.json"));assert reconstruct(compact)["pilot_J"] is not None
 assert runner.usage(prepared)["tokens"]["prompt_token_count"]==303
 runner.run(prepared,resume=True,client=Fake([]),evaluate=lambda *a:pytest.fail("duplicate evaluation"))
 assert len(fake.calls)==3
 # Tampering with a checkpoint is rejected even on completed resume.
 cp.write_bytes(cp.read_bytes()+b" ")
 with pytest.raises(ValueError,match="sealed artifact integrity"):runner.run(prepared,resume=True,client=Fake([]))

def test_invalid_schema_outside_domain_and_timeout_all_consume_without_repair(prepared):
 outside=canonical_nominal();outside["layout"]["source_P1"]["x"]=9.
 fake=Fake(['{"layout": 0,"layout":1}',outside,canonical_nominal()]);calls=[]
 def timeout(c,*args):
  calls.append(c);return {"candidate":c,"evaluation_status":"timeout","simulation_complete":False,"validation_complete":False,"failure_reasons":["injected_time_guard"]},dict.fromkeys(runner.store.RUNTIME_FIELDS,0)
 rows=runner.run(prepared,client=fake,evaluate=timeout)
 assert [r["outcome"] for r in rows]==["invalid_proposal","out_of_domain","timeout/incomplete"]
 assert len(calls)==1 and len(fake.calls)==3 and all(r["M"] is None and r["J"] is None for r in rows)
 assert rows[1]["geometrically_valid"] is False and rows[2]["geometrically_valid"] is True
 assert runner.read(prepared/"proposal_001/proposal.json")["candidate"]==outside
 assert reconstruct(prepared/"proposal_000/compact_rejection.json")["evaluation_status"]=="invalid_proposal"

def test_physical_crash_is_infrastructure_stop_and_explicit_resume_skips_it(prepared):
 fake=Fake([canonical_nominal() for _ in range(3)])
 def crashed(*args):raise RuntimeError("injected physical runner crash")
 first=runner.run(prepared,client=fake,evaluate=crashed)
 assert len(first)==1 and first[0]["outcome"]=="infrastructure_error" and len(fake.calls)==1
 assert first[0]["evaluation_result"]["budget_accounting"]["reserved_candidate_wall_s"]==1800
 rows=runner.run(prepared,resume=True,client=Fake([canonical_nominal(),canonical_nominal()]),evaluate=fake_eval)
 assert len(rows)==3 and rows[0]["outcome"]=="infrastructure_error" and all(r["complete"] for r in rows[1:])

def test_unknown_API_crash_does_not_repeat_request(prepared):
 fake=Fake([KeyboardInterrupt("injected API process crash")])
 with pytest.raises(KeyboardInterrupt):runner.run(prepared,client=fake)
 forbidden=Fake([])
 rows=runner.run(prepared,resume=True,client=forbidden)
 assert len(rows)==1 and rows[0]["outcome"]=="infrastructure_error" and not forbidden.calls
 assert runner.usage(prepared)["attempts"]==1

def test_saved_raw_response_recovered_without_new_API(prepared,monkeypatch):
 fake=Fake([canonical_nominal()]);original=protocol.parse
 monkeypatch.setattr(protocol,"parse",lambda *a:(_ for _ in ()).throw(KeyboardInterrupt("after raw fsync")))
 with pytest.raises(KeyboardInterrupt):runner.generate_slot(prepared,0,fake)
 monkeypatch.setattr(protocol,"parse",original)
 record=runner.generate_slot(prepared,0,Fake([]))
 assert record["candidate"]==canonical_nominal() and len(fake.calls)==1

def test_context_corruption_blocks_before_API(prepared):
 (prepared/"context/scene.png").write_bytes(b"bad")
 fake=Fake([])
 with pytest.raises(ValueError,match="context integrity"):runner.run(prepared,client=fake)
 assert not fake.calls

@pytest.mark.parametrize("mutation",["extra","allocation","parking","nonfinite","bool","order"])
def test_parser_rejects_without_repair(mutation):
 c=canonical_nominal()
 if mutation=="extra":c["score"]=1
 elif mutation=="allocation":c["allocation"]["P1"]["robot"]="UR5e"
 elif mutation=="parking":c["schedule"]["actions"].pop(5)
 elif mutation=="nonfinite":c["layout"]["source_P1"]["yaw"]=float("nan")
 elif mutation=="bool":c["layout"]["source_P1"]["x"]=True
 else:c["schedule"]["actions"][0],c["schedule"]["actions"][1]=c["schedule"]["actions"][1],c["schedule"]["actions"][0]
 before=copy.deepcopy(c)
 with pytest.raises((ValueError,TypeError)):protocol.parse(c)
 assert repr(c)==repr(before)

def test_versioned_archive_integrity_and_no_executable_resume(tmp_path):
 from thesis.experiments.case2_historical_fixtures import load_archive,CATALOG
 reports,protected=load_archive();assert len(reports)==3 and protected
 with pytest.raises(ValueError,match="unsupported historical"):load_archive(version="v2")
 for name in CATALOG:(tmp_path/name).write_bytes((ROOT/"results/case2/cycle_v2"/name).read_bytes())
 first=tmp_path/next(iter(CATALOG));first.write_bytes(first.read_bytes()+b" ")
 with pytest.raises(ValueError,match="SHA256 mismatch"):load_archive(root=tmp_path)


def test_transient_API_retry_records_attempts_same_image_no_extra_proposal(prepared):
 from google.genai.errors import ServerError
 fake=Fake([ServerError(503,{"error":{"message":"injected transient"}}),canonical_nominal()]);delays=[]
 record=runner.generate_slot(prepared,0,fake,sleep_fn=delays.append)
 assert record["outcome"]=="parsed" and len(fake.calls)==2 and delays==[15.]
 assert record["telemetry"]["retries"]==1 and runner.usage(prepared)["attempts"]==2
 assert len(list((prepared/"proposal_000").glob("attempt_*_error.json")))==1
 assert fake.calls[0]["contents"][1].inline_data.data==fake.calls[1]["contents"][1].inline_data.data
 assert runner.read(prepared/"results.json")["rows"]==[]

def test_persistent_API_error_consumes_one_and_stops_no_replacement(prepared):
 from google.genai.errors import ClientError
 fake=Fake([ClientError(403,{"error":{"message":"injected denial"}})])
 rows=runner.run(prepared,client=fake,sleep_fn=lambda _:pytest.fail("nontransient retry"))
 assert len(rows)==1 and rows[0]["outcome"]=="infrastructure_error" and len(fake.calls)==1
 assert reconstruct(prepared/"proposal_000/compact_rejection.json")["evaluation_status"]=="infrastructure_error"


@pytest.mark.parametrize("index",[-1,3,True])
def test_no_unregistered_proposal_can_be_generated(prepared,index):
 fake=Fake([])
 with pytest.raises(ValueError,match="outside preregistered count"):runner.generate_slot(prepared,index,fake)
 assert not fake.calls and not list(prepared.glob("proposal_*"))
