"""Preregister, generate and evaluate exactly three Case2 Gemini proposals.

Reuses the shared structured adapter unchanged, and the physical pilot runner.
No feedback, proposal repair, selection, or implicit API/physical crash retry.
"""
import argparse,copy,hashlib,json,os,sys,time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/"src"),str(ROOT/"scripts/case2")]
from thesis.experiments import case2_vlm_protocol_v1 as protocol
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks import case2_cycle_checkpoint_v2 as store
from thesis.llm.gemini_structured_generator import GeminiStructuredGenerator
from thesis.llm.image_attachment import ImageAttachment
from journal_windows_v2 import Journal,atomic_json
from compact_export_v2 import save_compact
import pilot_v1 as pilot

def read(path):return json.loads(Path(path).read_bytes())
def code_hashes():
 hashes=pilot.code_hashes()
 for path in (Path(__file__),Path(protocol.__file__),ROOT/"src/thesis/llm/gemini_structured_generator.py",
              ROOT/"src/thesis/llm/image_attachment.py",ROOT/"src/thesis/experiments/industrial_kitting_protocol.py",
              ROOT/"src/thesis/visualization/case2_initial_scene_v1.py"):
  hashes[path.relative_to(ROOT).as_posix()]=store.file_sha(path)
 return hashes

def check_image(image,manifest):
 image=Path(image);m=read(manifest);signed=dict(m);sha=signed.pop("manifest_sha256",None)
 if sha!=fingerprint(signed) or m["image_sha256"]!=store.file_sha(image):raise ValueError("VLM image integrity")
 ImageAttachment(image.read_bytes())
 if not m.get("repeat_capture_identical") or m.get("physical_markers_added") or m["annotation_mode"]!="none":raise ValueError("VLM scene manifest contract")
 return m

def prepare(root,image,manifest):
 root=Path(root).resolve();image=Path(image).resolve();manifest=Path(manifest).resolve()
 if root.exists():raise ValueError("fresh VLM root required")
 m=check_image(image,manifest);root.mkdir(parents=True);(root/"context").mkdir()
 (root/"context/scene.png").write_bytes(image.read_bytes());(root/"context/manifest.json").write_bytes(manifest.read_bytes())
 text=protocol.prompt(m);(root/"prompt.txt").write_bytes(text.encode("utf-8"));atomic_json(root/"response_schema.json",protocol.response_schema())
 reg={"schema":protocol.VERSION,"count":3,"generation_seeds":list(protocol.SEEDS),"planning_seed":7,
  "model_settings":protocol.settings(),"api_protocol":"one structured candidate per proposal; transport retries only as existing adapter; no feedback or replacement",
  "candidate_contract":"case2_cycle_candidate_v2; exact keys; nominal allocation; sequential_actions_v2 with explicit parks",
  "validator":pilot.validator_contract(),"code_sha256":code_hashes(),"domain_input_sha256":dict(protocol.model.load_case2_domain_definition().input_sha256),
  "image_sha256":store.file_sha(root/"context/scene.png"),"image_manifest_sha256":store.file_sha(root/"context/manifest.json"),
  "prompt_sha256":store.file_sha(root/"prompt.txt"),"schema_sha256":store.file_sha(root/"response_schema.json"),
  "objective":{"M0":protocol.model.M0,"A0":protocol.model.A0,"weights":[.5,.5],"clamping":False,"complete_only":True},
  "accounting":"All three slots consumed, including invalid schema, outside domain and inconclusive. Unknown API/physical crash consumes slot as infrastructure error, stops; explicit resume skips consumed slots.",
  "maximum_physical_wall_s":5400,"maximum_API_attempts":3*protocol.settings()["api_max_attempts"],"preregistered_before_API":True}
 atomic_json(root/"manifest.json",reg);(root/"manifest.sha256").write_text(store.file_sha(root/"manifest.json")+"\n",encoding="ascii")
 atomic_json(root/"results.json",{"schema":"case2_vlm_results_v1","rows":[],"sha256":fingerprint([])})
 return reg

def verified(root):
 root=Path(root).resolve();reg=read(root/"manifest.json")
 if store.file_sha(root/"manifest.json")!=(root/"manifest.sha256").read_text().strip():raise ValueError("VLM manifest integrity")
 if reg["schema"]!=protocol.VERSION or reg["count"]!=3 or reg["generation_seeds"]!=list(protocol.SEEDS):raise ValueError("VLM preregistration changed")
 if reg["model_settings"]!=protocol.settings() or reg["code_sha256"]!=code_hashes():raise ValueError("VLM code/model changed")
 if fingerprint(reg["validator"])!=fingerprint(pilot.validator_contract()) or reg["domain_input_sha256"]!=dict(protocol.model.load_case2_domain_definition().input_sha256):raise ValueError("VLM physics/domain changed")
 for key,path in (("image_sha256","context/scene.png"),("image_manifest_sha256","context/manifest.json"),("prompt_sha256","prompt.txt"),("schema_sha256","response_schema.json")):
  if reg[key]!=store.file_sha(root/path):raise ValueError("VLM context integrity:"+key)
 check_image(root/"context/scene.png",root/"context/manifest.json")
 if read(root/"response_schema.json")!=protocol.response_schema():raise ValueError("VLM response schema changed")
 return reg

def safe_error(exc):
 message=str(exc)
 for name in ("GEMINI_API","GEMINI_API_KEY","GOOGLE_API_KEY"):
  secret=os.getenv(name)
  if secret:message=message.replace(secret,"[redacted]")
 return {"type":type(exc).__name__,"message":message[:12000],"status_code":getattr(exc,"code",None)}

class RecordingClient:
 def __init__(self,client,directory,journal,request):
  self.client=client;self.directory=Path(directory);self.journal=journal;self.request=request
  self.models=SimpleNamespace(generate_content=self.generate_content);self.last_raw=None
 def generate_content(self,**kwargs):
  index=len(list(self.directory.glob("attempt_*_intent.json")));stem=f"attempt_{index:03d}"
  atomic_json(self.directory/(stem+"_intent.json"),{"request":self.request,"attempt":index,"operation":"generate_content","may_have_reached_API":True})
  self.journal.write("api_attempt_intent",attempt=index,request=self.request)
  began=time.perf_counter()
  try:response=self.client.models.generate_content(**kwargs)
  except Exception as exc:
   atomic_json(self.directory/(stem+"_error.json"),{"error":safe_error(exc),"wall_s":time.perf_counter()-began})
   self.journal.write("api_attempt_error",attempt=index,error=safe_error(exc));raise
  # Persist the entire SDK response BEFORE parsing or recording success.
  raw=response.model_dump(mode="json") if hasattr(response,"model_dump") else {"text":getattr(response,"text",None),"parsed":getattr(response,"parsed",None),"usage_metadata":getattr(response,"usage_metadata",None)}
  try:text=response.text
  except (ValueError,AttributeError):text=None
  parsed=getattr(response,"parsed",None)
  if hasattr(parsed,"model_dump"):parsed=parsed.model_dump(mode="json")
  self.last_raw={"sdk_response":raw,"text":text,"parsed":parsed,"request":self.request,"wall_s":time.perf_counter()-began,"attempt":index}
  path=self.directory/(stem+"_response.json");atomic_json(path,self.last_raw)
  self.journal.write("api_response_saved",attempt=index,response_sha256=store.file_sha(path))
  return response

def generate_slot(root,index,client=None,sleep_fn=time.sleep):
 if type(index) is not int or index not in range(protocol.COUNT):raise ValueError("VLM proposal index outside preregistered count")
 root=Path(root).resolve();reg=verified(root);directory=root/f"proposal_{index:03d}";directory.mkdir(exist_ok=True)
 receipt=directory/"proposal.json";journal=Journal(directory)
 if receipt.exists():
  record=read(receipt)
  if record.get("raw_response") and store.file_sha(root/record["raw_response"])!=record["raw_response_sha256"]:raise ValueError("VLM raw response integrity")
  if record.get("candidate") is not None and fingerprint(record["candidate"])!=record["candidate_sha256"]:raise ValueError("VLM parsed candidate integrity")
  return record
 responses=sorted(directory.glob("attempt_*_response.json"))
 if len(responses)>1:raise ValueError("multiple successful responses for one proposal")
 telemetry=None;api_error=None;began=time.perf_counter()
 if responses:raw=read(responses[0])
 elif list(directory.glob("attempt_*_intent.json")):
  # The adapter's in-process retry was interrupted, or the API outcome is
  # unknown. Never repeat the request across process boundaries.
  record={"index":index,"outcome":"infrastructure_error","candidate":None,"error":{"type":"UnsealedAPICrash","message":"No sealed response; no implicit API retry"},"reserved_candidate_wall_s":1800}
  atomic_json(receipt,record);return record
 else:
  if client is None:
   from google import genai
   key=os.getenv("GEMINI_API")
   if not key:raise RuntimeError("Missing GEMINI_API environment variable")
   client=genai.Client(api_key=key)
  request={"model_settings":reg["model_settings"],"seed":reg["generation_seeds"][index],"proposal_index":index,
   "prompt_sha256":reg["prompt_sha256"],"schema_sha256":reg["schema_sha256"],"image_sha256":reg["image_sha256"]}
  proxy=RecordingClient(client,directory,journal,request)
  adapter=GeminiStructuredGenerator(**reg["model_settings"],client=proxy,telemetry_enabled=True,sleep_fn=sleep_fn)
  try:adapter.generate(prompt=(root/"prompt.txt").read_text(encoding="utf-8"),response_schema=read(root/"response_schema.json"),
       seed=reg["generation_seeds"][index],attachment=ImageAttachment((root/"context/scene.png").read_bytes()))
  except Exception as exc:api_error=safe_error(exc)
  telemetry=adapter.last_generate_telemetry;raw=proxy.last_raw
  if raw is None:
   record={"index":index,"outcome":"infrastructure_error","candidate":None,"error":api_error,"telemetry":telemetry,
           "wall_s":time.perf_counter()-began,"reserved_candidate_wall_s":1800}
   atomic_json(receipt,record);return record
 try:
  candidate=protocol.parse(raw["text"] if raw.get("text") else raw["parsed"])
  record={"index":index,"outcome":"parsed","candidate":candidate,"candidate_sha256":fingerprint(candidate),"rejection_reason":None}
 except Exception as exc:
  record={"index":index,"outcome":"invalid_proposal","candidate":None,"rejection_reason":safe_error(exc)}
 record.update(raw_response=str(sorted(directory.glob("attempt_*_response.json"))[0].relative_to(root)),
  raw_response_sha256=store.file_sha(sorted(directory.glob("attempt_*_response.json"))[0]),telemetry=telemetry,
  adapter_error=api_error,wall_s=time.perf_counter()-began)
 atomic_json(receipt,record);journal.write("proposal_saved",index=index,outcome=record["outcome"],candidate_sha256=record.get("candidate_sha256"))
 return record

def prepare_evaluation(root,index,record):
 directory=root/f"proposal_{index:03d}/evaluation";candidate=record["candidate"]
 if directory.exists():return directory
 directory.mkdir();(directory/"candidates").mkdir();atomic_json(directory/"candidates/0000.json",candidate)
 atomic_json(directory/"manifest.json",{"count":1,"candidates":[{"index":0,"path":"candidates/0000.json","sha256":fingerprint(candidate),"file_sha256":store.file_sha(directory/"candidates/0000.json")}],
  "validator":pilot.validator_contract(),"vlm_preregistration_sha256":store.file_sha(root/"manifest.json"),"proposal_index":index})
 atomic_json(directory/"results.json",{"schema":"case2_pilot_results_v1","rows":[],"sha256":fingerprint([])})
 atomic_json(directory/"state.json",{"schema":"case2_pilot_state_v1","next_index":0,"consumed":0,"active":None,"finished":False})
 return directory

def verify_evaluation(directory,root,index,record):
 verified(root);manifest=read(directory/"manifest.json");candidate=read(directory/"candidates/0000.json")
 expected={"count":1,"candidates":[{"index":0,"path":"candidates/0000.json","sha256":record["candidate_sha256"],"file_sha256":store.file_sha(directory/"candidates/0000.json")}],
  "validator":pilot.validator_contract(),"vlm_preregistration_sha256":store.file_sha(root/"manifest.json"),"proposal_index":index}
 if fingerprint(manifest)!=fingerprint(expected) or candidate!=record["candidate"] or fingerprint(candidate)!=record["candidate_sha256"]:raise ValueError("VLM evaluation candidate integrity")
 return manifest

def usage(root):
 totals={};attempts=0;responses=0
 for path in root.glob("proposal_*/attempt_*_intent.json"):attempts+=1
 for path in root.glob("proposal_*/attempt_*_response.json"):
  responses+=1;u=read(path)["sdk_response"].get("usage_metadata") or {}
  for key,value in u.items():
   if type(value) is int:totals[key]=totals.get(key,0)+value
 return {"attempts":attempts,"successful_responses":responses,"tokens":totals,"billed_cost_usd":None,
         "cost_notice":"API usage is recorded verbatim per attempt; the SDK does not return invoice cost. Pricing estimates, when added, are separate from billing."}

def run(root,*,resume=False,client=None,evaluate=None,sleep_fn=time.sleep):
 root=Path(root).resolve();reg=verified(root);began=time.perf_counter()
 marker=root/"execution_started.json"
 if marker.exists() and not resume:raise ValueError("VLM explicit resume required")
 if not marker.exists():atomic_json(marker,{"manifest_sha256":store.file_sha(root/"manifest.json")})
 manager=root/"manager";manager.mkdir(exist_ok=True);guard=Journal(manager)
 lockdir=root/"manager_lock";lockdir.mkdir(exist_ok=True);writer=Journal(lockdir)
 existing=read(root/"results.json")
 if existing["sha256"]!=fingerprint(existing["rows"]):raise ValueError("VLM result ledger integrity")
 rows=[]
 invocations=root/"invocations";invocations.mkdir(exist_ok=True)
 invocation=len(list(invocations.glob("*_started.json")))
 atomic_json(invocations/f"{invocation:03d}_started.json",{"resume":resume,"manifest_sha256":store.file_sha(root/"manifest.json")})
 def finish_invocation():
  atomic_json(invocations/f"{invocation:03d}_finished.json",{"wall_s":time.perf_counter()-began,"consumed":len(rows),"finished":len(rows)==3})
  known=[read(p)["wall_s"] for p in invocations.glob("*_finished.json")]
  atomic_json(root/"execution_wall.json",{"completed_invocations_wall_s":sum(known),"invocations_completed":len(known),
   "invocations_unsealed":len(list(invocations.glob("*_started.json")))-len(known),"finished":len(rows)==3})
 def publish():
  atomic_json(root/"results.json",{"schema":"case2_vlm_results_v1","rows":rows,"sha256":fingerprint(rows),"consumed":len(rows),"finished":len(rows)==3,"api":usage(root)})
 with writer._writer():
  for index in range(3):
   directory=root/f"proposal_{index:03d}";summary=directory/"summary.json"
   if summary.exists():
    row=read(summary)
    if row["proposal_sha256"]!=store.file_sha(directory/"proposal.json"):raise ValueError("VLM sealed proposal changed")
    if len(existing["rows"])>index and existing["rows"][index]!=row:raise ValueError("VLM sealed result changed")
    for name,sha in row["sealed_artifact_sha256"].items():
     path=(directory/name).resolve()
     if not path.is_relative_to(directory) or store.file_sha(path)!=sha:raise ValueError("VLM sealed artifact integrity:"+name)
    rows.append(row);publish();continue
   guard.write("proposal_start",index=index)
   proposal=generate_slot(root,index,client,sleep_fn)
   row={"index":index,"proposal_sha256":store.file_sha(directory/"proposal.json"),"candidate_sha256":proposal.get("candidate_sha256"),
        "outcome":proposal["outcome"],"geometrically_valid":None,"complete":False,"M":None,"A":None,"J":None,
        "API_wall_s":proposal.get("wall_s"),"evaluation_wall_s":0.}
   if proposal["outcome"]=="parsed":
    evaluation=prepare_evaluation(root,index,proposal)
    domain=protocol.model.preflight(proposal["candidate"]);row["geometrically_valid"]=domain["in_domain"]
    atomic_json(directory/"domain.json",domain)
    with patch.object(pilot,"verified",lambda d:verify_evaluation(Path(d),root,index,proposal)):
     state=pilot.run(evaluation,resume=(evaluation/"execution_started.json").exists(),evaluate=evaluate)
    if not state["finished"] and not state.get("halt_reason"):
     guard.write("evaluation_paused",index=index);publish();finish_invocation();return rows
    sub=read(evaluation/"results.json")["rows"][0]
    row.update(outcome=sub["outcome"],complete=sub["outcome"]=="feasible",M=sub.get("makespan_s"),J=sub.get("J"),
      A=(sub.get("area") or {}).get("area_m2"),evaluation_wall_s=sub.get("wall_s"),evaluation_result=sub,
      evaluation_source_sha256=store.file_sha(evaluation/sub["source"]))
   else:
    result={"evaluation_status":proposal["outcome"],"simulation_complete":False,"validation_complete":False,
       "makespan_s":None,"proposal":proposal,"image_sha256":reg["image_sha256"],"failure_reasons":[proposal.get("rejection_reason") or proposal.get("error")]}
    save_compact(result,None,directory/"compact_rejection.json")
    row["rejection_reason"]=proposal.get("rejection_reason") or proposal.get("error")
   row["sealed_artifact_sha256"]={str(p.relative_to(directory)):store.file_sha(p) for p in directory.rglob("*") if p.is_file() and p.name not in (".journal.lock","journal.lock","status.json","progress.jsonl","journal_pending.json") and not p.name.endswith(".tmp")}
   atomic_json(summary,row);rows.append(row);publish();guard.write("proposal_consumed",index=index,outcome=row["outcome"])
   print(json.dumps({"event":"VLM_proposal_end",**row}),flush=True)
   if row["outcome"]=="infrastructure_error":break
  finish_invocation()
 return rows

if __name__=="__main__":
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument("mode",choices=("prepare","run","resume"));parser.add_argument("--root",type=Path,required=True)
 parser.add_argument("--image",type=Path);parser.add_argument("--image-manifest",type=Path);parser.add_argument("--execute-three-real-proposals",action="store_true")
 args=parser.parse_args()
 if args.mode=="prepare":print(json.dumps(prepare(args.root,args.image,args.image_manifest),indent=2))
 else:
  if not args.execute_three_real_proposals:parser.error("explicit real-three-proposal execution flag required")
  print(json.dumps(run(args.root,resume=args.mode=="resume"),indent=2))
