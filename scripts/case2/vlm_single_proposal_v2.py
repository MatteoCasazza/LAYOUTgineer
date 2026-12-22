"""Preregister, generate and evaluate exactly ONE Case2 Gemini v2 selector.

Reuses the shared structured adapter unchanged, and the physical pilot runner.
No feedback, proposal repair, selection, or implicit API/physical crash retry.
"""
import argparse,json,os,sys,time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/"src"),str(ROOT/"scripts/case2")]
from thesis.experiments import case2_vlm_protocol_v2 as protocol
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks import case2_cycle_checkpoint_v2 as store
from thesis.llm.gemini_structured_generator import GeminiStructuredGenerator
from thesis.llm.image_attachment import ImageAttachment
from journal_windows_v2 import Journal,atomic_json
from compact_export_v2 import save_compact,reconstruct
import pilot_v1 as pilot

def read(path):return json.loads(Path(path).read_bytes())
def code_hashes():
 hashes=pilot.code_hashes()
 for path in (Path(__file__),Path(protocol.__file__),protocol.CATALOG,ROOT/"src/thesis/experiments/case2_vlm_protocol_v1.py",ROOT/"scripts/case2/vlm_three_proposals_v1.py",ROOT/"src/thesis/llm/gemini_structured_generator.py",
              ROOT/"src/thesis/llm/image_attachment.py",ROOT/"src/thesis/experiments/industrial_kitting_protocol.py",
              ROOT/"src/thesis/visualization/case2_initial_scene_v1.py"):
  hashes[path.relative_to(ROOT).as_posix()]=store.file_sha(path)
 return hashes

from vlm_three_proposals_v1 import check_image,RecordingClient,safe_error,usage

def prepare(root,image,manifest):
 root=Path(root).resolve();image=Path(image).resolve();manifest=Path(manifest).resolve()
 if root.exists():raise ValueError("fresh VLM root required")
 m=check_image(image,manifest);root.mkdir(parents=True);(root/"context").mkdir()
 (root/"context/scene.png").write_bytes(image.read_bytes());(root/"schedule_catalog.json").write_bytes(protocol.CATALOG.read_bytes());(root/"context/manifest.json").write_bytes(manifest.read_bytes())
 text=protocol.prompt(m);(root/"prompt.txt").write_bytes(text.encode("utf-8"));atomic_json(root/"response_schema.json",protocol.response_schema())
 reg={"schema":protocol.VERSION,"count":protocol.COUNT,"generation_seeds":list(protocol.SEEDS),"planning_seed":7,
  "model_settings":protocol.settings(),"api_protocol":"one structured candidate per proposal; transport retries only as existing adapter; no feedback or replacement",
  "candidate_contract":"v2 selector: ten poses and order_id only; deterministic catalog decoding to case2_cycle_candidate_v2; no repair",
  "validator":pilot.validator_contract(),"reachability_preflight":pilot.preflight_contract(),"code_sha256":code_hashes(),"domain_input_sha256":dict(protocol.model.load_case2_domain_definition().input_sha256),
  "image_sha256":store.file_sha(root/"context/scene.png"),"image_manifest_sha256":store.file_sha(root/"context/manifest.json"),
  "prompt_sha256":store.file_sha(root/"prompt.txt"),"schema_sha256":store.file_sha(root/"response_schema.json"),
  "objective":{"M0":protocol.model.M0,"A0":protocol.model.A0,"weights":[.5,.5],"clamping":False,"complete_only":True},
  "accounting":"The single slot consumed, including invalid schema, outside domain and inconclusive. Unknown API/physical crash consumes slot as infrastructure error, stops; explicit resume skips consumed slots.",
  "maximum_physical_wall_s":1800,"maximum_API_attempts":protocol.COUNT*protocol.settings()["api_max_attempts"],"preregistered_before_API":True,"catalog_sha256":protocol.CATALOG_SHA256,"catalog_file_sha256":store.file_sha(root/"schedule_catalog.json")}
 atomic_json(root/"manifest.json",reg);(root/"manifest.sha256").write_text(store.file_sha(root/"manifest.json")+"\n",encoding="ascii")
 atomic_json(root/"results.json",{"schema":"case2_vlm_results_v2","rows":[],"sha256":fingerprint([])})
 return reg

def verified(root):
 root=Path(root).resolve();reg=read(root/"manifest.json")
 if store.file_sha(root/"manifest.json")!=(root/"manifest.sha256").read_text().strip():raise ValueError("VLM manifest integrity")
 if reg["schema"]!=protocol.VERSION or reg["count"]!=protocol.COUNT or reg["generation_seeds"]!=list(protocol.SEEDS):raise ValueError("VLM preregistration changed")
 if reg["model_settings"]!=protocol.settings() or reg["code_sha256"]!=code_hashes():raise ValueError("VLM code/model changed")
 if reg.get("reachability_preflight")!=pilot.preflight_contract():raise ValueError("VLM preflight changed")
 if fingerprint(reg["validator"])!=fingerprint(pilot.validator_contract()) or reg["domain_input_sha256"]!=dict(protocol.model.load_case2_domain_definition().input_sha256):raise ValueError("VLM physics/domain changed")
 for key,path in (("image_sha256","context/scene.png"),("image_manifest_sha256","context/manifest.json"),("prompt_sha256","prompt.txt"),("schema_sha256","response_schema.json")):
  if reg[key]!=store.file_sha(root/path):raise ValueError("VLM context integrity:"+key)
 check_image(root/"context/scene.png",root/"context/manifest.json")
 if reg["catalog_sha256"]!=protocol.CATALOG_SHA256 or reg["catalog_file_sha256"]!=store.file_sha(root/"schedule_catalog.json"):raise ValueError("VLM v2 catalog bundle integrity")
 protocol.catalog(root/"schedule_catalog.json")
 if read(root/"response_schema.json")!=protocol.response_schema():raise ValueError("VLM response schema changed")
 return reg


def artifact_ref(path):return {"path":Path(path).name,"file_sha256":store.file_sha(path),"sha256":fingerprint(read(path))}
def save_artifact(path,value):
 path=Path(path)
 if path.exists():
  if fingerprint(read(path))!=fingerprint(value):raise RuntimeError("VLM v2 interrupted artifact mismatch:"+path.name)
 else:atomic_json(path,value)
 return artifact_ref(path)
def verify_artifact(directory,ref):
 path=(directory/ref["path"]).resolve()
 if not path.is_relative_to(directory) or store.file_sha(path)!=ref["file_sha256"] or fingerprint(read(path))!=ref["sha256"]:raise ValueError("VLM v2 artifact integrity")
 return read(path)

def generate_slot(root,index,client=None,sleep_fn=time.sleep):
 if type(index) is not int or index not in range(protocol.COUNT):raise ValueError("VLM proposal index outside preregistered count")
 root=Path(root).resolve();reg=verified(root);directory=root/f"proposal_{index:03d}";directory.mkdir(exist_ok=True)
 receipt=directory/"proposal.json";journal=Journal(directory)
 if receipt.exists():
  record=read(receipt)
  if record.get("raw_response") and store.file_sha(root/record["raw_response"])!=record["raw_response_sha256"]:raise ValueError("VLM raw response integrity")
  if record.get("candidate") is not None and fingerprint(record["candidate"])!=record["candidate_sha256"]:raise ValueError("VLM parsed candidate integrity")
  for key in ("selector_ref","candidate_ref"):
   if record.get(key):verify_artifact(directory,record[key])
  if record.get("candidate") is not None:
   if protocol.decode(read(directory/record["selector_ref"]["path"]))!=record["candidate"] or read(directory/record["candidate_ref"]["path"])!=record["candidate"]:raise ValueError("VLM v2 decode integrity")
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
   "prompt_sha256":reg["prompt_sha256"],"schema_sha256":reg["schema_sha256"],"image_sha256":reg["image_sha256"],"catalog_sha256":reg["catalog_sha256"],"protocol_version":protocol.VERSION}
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
 selector=None
 try:
  selector=protocol.json_value(raw["text"] if raw.get("text") else raw["parsed"])
  selector_ref=save_artifact(directory/"selector.json",selector)
  selector=protocol.parse(selector)
  candidate=protocol.decode(selector)
  candidate_ref=save_artifact(directory/"candidate_decoded.json",candidate)
  record={"index":index,"outcome":"parsed","selector_ref":selector_ref,"selector_sha256":fingerprint(selector),
   "candidate":candidate,"candidate_ref":candidate_ref,"candidate_sha256":fingerprint(candidate),
   "catalog_sha256":protocol.CATALOG_SHA256,"order_id":selector["order_id"],"rejection_reason":None}
 except (ValueError,TypeError,KeyError) as exc:
  record={"index":index,"outcome":"invalid_proposal","candidate":None,"rejection_reason":safe_error(exc)}
  if (directory/"selector.json").exists():
   record.update(selector_ref=artifact_ref(directory/"selector.json"),selector_sha256=fingerprint(read(directory/"selector.json")))
 record.update(catalog_sha256=protocol.CATALOG_SHA256,raw_response=str(sorted(directory.glob("attempt_*_response.json"))[0].relative_to(root)),
  raw_response_sha256=store.file_sha(sorted(directory.glob("attempt_*_response.json"))[0]),telemetry=telemetry,
  adapter_error=api_error,wall_s=time.perf_counter()-began)
 atomic_json(receipt,record);journal.write("proposal_saved",index=index,outcome=record["outcome"],candidate_sha256=record.get("candidate_sha256"))
 return record

def prepare_evaluation(root,index,record):
 directory=root/f"proposal_{index:03d}/evaluation";candidate=record["candidate"]
 if (directory/"execution_started.json").exists():return directory
 directory.mkdir(exist_ok=True);(directory/"candidates").mkdir(exist_ok=True);save_artifact(directory/"candidates/0000.json",candidate)
 save_artifact(directory/"manifest.json",{"count":1,"candidates":[{"index":0,"path":"candidates/0000.json","sha256":fingerprint(candidate),"file_sha256":store.file_sha(directory/"candidates/0000.json")}],
  "validator":pilot.validator_contract(),"reachability_preflight":pilot.preflight_contract(),"vlm_preregistration_sha256":store.file_sha(root/"manifest.json"),"proposal_index":index})
 save_artifact(directory/"results.json",{"schema":"case2_pilot_results_v1","rows":[],"sha256":fingerprint([])})
 save_artifact(directory/"state.json",{"schema":"case2_pilot_state_v1","next_index":0,"consumed":0,"active":None,"finished":False})
 return directory

def verify_evaluation(directory,root,index,record):
 verified(root);manifest=read(directory/"manifest.json");candidate=read(directory/"candidates/0000.json")
 expected={"count":1,"candidates":[{"index":0,"path":"candidates/0000.json","sha256":record["candidate_sha256"],"file_sha256":store.file_sha(directory/"candidates/0000.json")}],
  "validator":pilot.validator_contract(),"reachability_preflight":pilot.preflight_contract(),"vlm_preregistration_sha256":store.file_sha(root/"manifest.json"),"proposal_index":index}
 if fingerprint(manifest)!=fingerprint(expected) or candidate!=record["candidate"] or fingerprint(candidate)!=record["candidate_sha256"]:raise ValueError("VLM evaluation candidate integrity")
 return manifest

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
  atomic_json(invocations/f"{invocation:03d}_finished.json",{"wall_s":time.perf_counter()-began,"consumed":len(rows),"finished":len(rows)==protocol.COUNT})
  known=[read(p)["wall_s"] for p in invocations.glob("*_finished.json")]
  atomic_json(root/"execution_wall.json",{"completed_invocations_wall_s":sum(known),"invocations_completed":len(known),
   "invocations_unsealed":len(list(invocations.glob("*_started.json")))-len(known),"finished":len(rows)==protocol.COUNT})
 def publish():
  atomic_json(root/"results.json",{"schema":"case2_vlm_results_v2","rows":rows,"sha256":fingerprint(rows),"consumed":len(rows),"finished":len(rows)==protocol.COUNT,"api":usage(root)})
 with writer._writer():
  for index in range(protocol.COUNT):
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
        "outcome":proposal["outcome"],"selector_sha256":proposal.get("selector_sha256"),"order_id":proposal.get("order_id"),"catalog_sha256":protocol.CATALOG_SHA256,"geometrically_valid":None,"complete":False,"M":None,"A":None,"J":None,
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
    compact=directory/"compact_rejection.json"
    if compact.exists():
     if fingerprint(reconstruct(compact))!=fingerprint(result):raise ValueError("VLM v2 rejection report integrity")
    else:save_compact(result,None,compact)
    row["rejection_reason"]=proposal.get("rejection_reason") or proposal.get("error")
   row["sealed_artifact_sha256"]={str(p.relative_to(directory)):store.file_sha(p) for p in directory.rglob("*") if p.is_file() and p.name not in (".journal.lock","journal.lock","status.json","progress.jsonl","journal_pending.json") and not p.name.endswith(".tmp")}
   atomic_json(summary,row);rows.append(row);publish();guard.write("proposal_consumed",index=index,outcome=row["outcome"])
   print(json.dumps({"event":"VLM_proposal_end",**row}),flush=True)
   if row["outcome"]=="infrastructure_error":break
  finish_invocation()
 return rows

if __name__=="__main__":
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument("mode",choices=("prepare","run","resume"));parser.add_argument("--root",type=Path,required=True)
 parser.add_argument("--image",type=Path);parser.add_argument("--image-manifest",type=Path);parser.add_argument("--execute-one-real-proposal",action="store_true")
 args=parser.parse_args()
 if args.mode=="prepare":print(json.dumps(prepare(args.root,args.image,args.image_manifest),indent=2))
 else:
  if not args.execute_one_real_proposal:parser.error("explicit single-real-proposal execution flag required")
  print(json.dumps(run(args.root,resume=args.mode=="resume"),indent=2))
