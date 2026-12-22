"""Prepare/run/resume the opt-in Case2 VLM batch/refinement loop.

One Gemini request per generation (plus the unchanged transport retries).
Every reserved proposal slot is accounted for, including count/schema errors.
"""
import argparse,hashlib,json,os,sys,time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/"src"),str(ROOT/"scripts/case2")]
from thesis.experiments import case2_vlm_loop_v1 as model
import vlm_single_proposal_v2 as v2
import pilot_v1 as pilot
from journal_windows_v2 import Journal,atomic_json
import stop_feedback_v2
from compact_export_v2 import save_compact,reconstruct
from thesis.llm.gemini_structured_generator import GeminiStructuredGenerator
from thesis.llm.image_attachment import ImageAttachment
read=v2.read
sha=v2.store.file_sha
fingerprint=v2.fingerprint


def code_hashes():
 values=v2.code_hashes()
 for p in (Path(__file__),Path(model.__file__),Path(stop_feedback_v2.__file__)):values[p.relative_to(ROOT).as_posix()]=sha(p)
 return values

def prepare(root,image,image_manifest,*,batch_size=6,generations=2,seed=7,top_k=2):
 if any(type(x) is not int or x<1 for x in (batch_size,generations,top_k)) or type(seed) is not int:raise ValueError("loop_configuration")
 root=Path(root).resolve()
 if root.exists():raise ValueError("fresh_loop_root_required")
 longest=root/"e"/f"proposal_{batch_size*generations-1:03d}"/"evaluation"/"0000_123456789abc"/"checkpoint_v2"/"objects"/("a"*64+".json")
 if os.name=="nt" and len(str(longest))>=259:raise ValueError("loop_output_path_too_long_choose_short_root")
 m=v2.check_image(image,image_manifest);root.mkdir(parents=True);(root/"context").mkdir()
 (root/"context/scene.png").write_bytes(Path(image).read_bytes());(root/"context/manifest.json").write_bytes(Path(image_manifest).read_bytes())
 (root/"schedule_catalog.json").write_bytes(model.selector.CATALOG.read_bytes())
 atomic_json(root/"response_schema.json",model.schema(batch_size))
 config={"batch_size":batch_size,"generations":generations,"generation_seed":seed,"top_k":top_k}
 manifest={"schema":model.VERSION,"config":config,"proposal_slots":batch_size*generations,"code_sha256":code_hashes(),
  "image_sha256":sha(root/"context/scene.png"),"image_manifest_sha256":sha(root/"context/manifest.json"),
  "catalog_sha256":model.selector.CATALOG_SHA256,"catalog_file_sha256":sha(root/"schedule_catalog.json"),
  "response_schema_sha256":sha(root/"response_schema.json"),"validator":pilot.validator_contract(),"reachability_preflight":pilot.preflight_contract(),"planning_seed":7,
  "model_settings":model.selector.settings(),"domain_input_sha256":dict(model.selector.model.load_case2_domain_definition().input_sha256),
  "objective":{"M0":model.selector.model.M0,"A0":model.selector.model.A0,"weights":[.5,.5],"complete_only":True,"clamping":False},
  "accounting":"Count every reserved slot; record all raw returned entries, including over/under-production. A malformed/count-mismatched batch consumes its reserved slots, never replaces them. No trajectory reuse. Infrastructure errors stop until explicit resume; unknown API operations never retried across processes.",
  "maximum_physical_wall_s":1800*batch_size*generations,"maximum_API_attempts":generations*model.selector.settings()["api_max_attempts"]}
 atomic_json(root/"manifest.json",manifest);(root/"manifest.sha256").write_text(sha(root/"manifest.json")+"\n",encoding="ascii")
 publish(root,[],[])
 return manifest

def verified(root):
 root=Path(root).resolve();m=read(root/"manifest.json")
 if sha(root/"manifest.json")!=(root/"manifest.sha256").read_text().strip() or m["schema"]!=model.VERSION:raise ValueError("loop_manifest_integrity")
 if m["code_sha256"]!=code_hashes() or m["model_settings"]!=model.selector.settings():raise ValueError("loop_code_model_changed")
 if fingerprint(m["validator"])!=fingerprint(pilot.validator_contract()) or m["planning_seed"]!=7:raise ValueError("loop_physics_changed")
 if m["domain_input_sha256"]!=dict(model.selector.model.load_case2_domain_definition().input_sha256):raise ValueError("loop_domain_changed")
 if m.get("reachability_preflight")!=pilot.preflight_contract():raise ValueError("loop_preflight_changed")
 for key,name in (("image_sha256","context/scene.png"),("image_manifest_sha256","context/manifest.json"),("catalog_file_sha256","schedule_catalog.json"),("response_schema_sha256","response_schema.json")):
  if m[key]!=sha(root/name):raise ValueError("loop_context_integrity:"+key)
 v2.check_image(root/"context/scene.png",root/"context/manifest.json");model.selector.catalog(root/"schedule_catalog.json")
 if read(root/"response_schema.json")!=model.schema(m["config"]["batch_size"]):raise ValueError("loop_schema_changed")
 return m

def api_accounting(root):
 tokens={};batches=[];wall=0.
 for path in sorted(root.glob("generation_*/api.json")):
  batch=read(path);batches.append({"generation":path.parent.name,**{k:batch.get(k) for k in ("outcome","reserved_slots","returned_count","extra_returned","unfilled_slots")}});wall+=batch.get("wall_s",0.)
  if batch.get("response"):
   usage=read(path.parent/batch["response"])["sdk_response"].get("usage_metadata") or {}
   for k,v in usage.items():
    if type(v) is int:tokens[k]=tokens.get(k,0)+v
 return {"attempts":len(list(root.glob("generation_*/attempt_*_intent.json"))),"responses":len(list(root.glob("generation_*/attempt_*_response.json"))),"tokens":tokens,"generation_wall_s":wall,"batches":batches,"billed_USD":None}

def publish(root,rows,generations):
 ranks=model.ranked(rows);payload={"rows":rows,"generations":generations}
 atomic_json(root/"results.json",{"schema":model.VERSION,"payload":payload,"sha256":fingerprint(payload),"consumed":len(rows),
  "best":{k:ranks[0][k] for k in ("generation","index","candidate_sha256","M","A","J")} if ranks else None,"API":api_accounting(root)})

def verify_seal(directory,record,root):
 for name,digest in record["sealed_artifact_sha256"].items():
  p=(directory/name).resolve()
  if not p.is_relative_to(directory) or sha(p)!=digest:raise ValueError("loop_sealed_artifact_integrity:"+name)
 for name,digest in record.get("evaluation_artifact_sha256",{}).items():
  p=(root/name).resolve()
  if not p.is_relative_to(root) or sha(p)!=digest:raise ValueError("loop_sealed_evaluation_integrity:"+name)

def generation_context(root,g,manifest,previous):
 d=root/f"generation_{g:03d}";d.mkdir(exist_ok=True)
 feedback=model.feedback(previous,manifest["config"]["top_k"]) if g else None
 text=model.prompt(read(root/"context/manifest.json"),manifest["config"]["batch_size"],g,feedback)
 prompt=d/"prompt.txt"
 if prompt.exists():
  if prompt.read_bytes()!=text.encode("utf-8"):raise ValueError("loop_prompt_integrity")
 else:prompt.write_bytes(text.encode("utf-8"))
 v2.save_artifact(d/"feedback.json",feedback)
 context={"schema":"case2_vlm_generation_v1","generation":g,"parent_manifest_sha256":sha(root/"manifest.json"),
  "prompt_sha256":sha(prompt),"feedback_sha256":sha(d/"feedback.json"),"image_sha256":manifest["image_sha256"],
  "seed":manifest["config"]["generation_seed"]+g,"count":manifest["config"]["batch_size"],
  "previous_rows_sha256":fingerprint(previous)}
 v2.save_artifact(d/"manifest.json",context)
 return d,context

def generate(root,d,context,manifest,client,sleep_fn):
 verified(root)
 receipt=d/"api.json";journal=Journal(d)
 if receipt.exists():
  r=read(receipt)
  if r.get("response") and sha(d/r["response"])!=r["response_sha256"]:raise ValueError("loop_raw_response_integrity")
  if r.get("returned_batch_sha256") and sha(d/"returned_batch.json")!=r["returned_batch_sha256"]:raise ValueError("loop_returned_batch_integrity")
  return r
 responses=sorted(d.glob("attempt_*_response.json"));raw=None;telemetry=None;error=None;began=time.perf_counter()
 if len(responses)>1:raise ValueError("loop_multiple_responses")
 if responses:raw=read(responses[0])
 elif list(d.glob("attempt_*_intent.json")):
  error={"type":"UnsealedAPICrash","message":"No durable response; no implicit API retry"}
 else:
  if client is None:
   from google import genai
   key=os.getenv("GEMINI_API")
   if not key:raise RuntimeError("Missing GEMINI_API environment variable")
   client=genai.Client(api_key=key)
  request={"generation":context["generation"],"seed":context["seed"],"prompt_sha256":context["prompt_sha256"],
   "image_sha256":manifest["image_sha256"],"schema_sha256":manifest["response_schema_sha256"],"catalog_sha256":manifest["catalog_sha256"],"model_settings":manifest["model_settings"]}
  image_bytes=(root/"context/scene.png").read_bytes()
  if hashlib.sha256(image_bytes).hexdigest()!=manifest["image_sha256"]:raise ValueError("loop_request_image_integrity")
  prompt_bytes=(d/"prompt.txt").read_bytes()
  if hashlib.sha256(prompt_bytes).hexdigest()!=context["prompt_sha256"]:raise ValueError("loop_request_prompt_integrity")
  proxy=v2.RecordingClient(client,d,journal,request)
  adapter=GeminiStructuredGenerator(**manifest["model_settings"],client=proxy,telemetry_enabled=True,sleep_fn=sleep_fn)
  try:adapter.generate(prompt=prompt_bytes.decode("utf-8"),response_schema=read(root/"response_schema.json"),
     seed=context["seed"],attachment=ImageAttachment(image_bytes))
  except Exception as exc:error=v2.safe_error(exc)
  raw=proxy.last_raw;telemetry=adapter.last_generate_telemetry
 if raw is None:
  result={"outcome":"infrastructure_error","error":error,"wall_s":time.perf_counter()-began,"telemetry":telemetry,"reserved_slots":context["count"]}
 else:
  expected={"prompt_sha256":context["prompt_sha256"],"image_sha256":manifest["image_sha256"],"seed":context["seed"]}
  if any(raw["request"].get(k)!=v for k,v in expected.items()):raise ValueError("loop_response_request_integrity")
  batch=None;failure=None
  try:
   batch=model.selector.json_value(raw["text"] if raw.get("text") else raw["parsed"])
   v2.save_artifact(d/"returned_batch.json",batch)
   model.selector.v1.exact(batch,("candidates",),"batch")
   if type(batch["candidates"]) is not list:raise ValueError("batch_candidates_array")
   if len(batch["candidates"])!=context["count"]:raise ValueError("batch_candidate_count_mismatch")
  except (ValueError,TypeError) as exc:failure=v2.safe_error(exc)
  returned=len(batch["candidates"]) if type(batch) is dict and type(batch.get("candidates")) is list else None
  response=sorted(d.glob("attempt_*_response.json"))[0]
  result={"outcome":"invalid_batch" if failure else "received","error":failure,"reserved_slots":context["count"],
   "returned_count":returned,"extra_returned":max(0,returned-context["count"]) if returned is not None else None,
   "unfilled_slots":max(0,context["count"]-returned) if returned is not None else context["count"],
   "response":response.name,"response_sha256":sha(response),"telemetry":telemetry,"wall_s":time.perf_counter()-began}
 if (d/"returned_batch.json").exists():result["returned_batch_sha256"]=sha(d/"returned_batch.json")
 atomic_json(receipt,result);journal.write("batch_response_sealed",outcome=result["outcome"],returned_count=result.get("returned_count"))
 return result

def proposal(d,index,batch):
 directory=d/f"proposal_{index:03d}";directory.mkdir(exist_ok=True)
 if batch["outcome"]!="received":
  return directory,{"outcome":"infrastructure_error" if batch["outcome"]=="infrastructure_error" else "invalid_proposal","error":batch["error"],"candidate":None}
 selector=read(d/"returned_batch.json")["candidates"][index];v2.save_artifact(directory/"selector.json",selector)
 try:
  candidate=model.selector.decode(selector);v2.save_artifact(directory/"candidate_decoded.json",candidate)
  result={"outcome":"parsed","selector":selector,"candidate":candidate,"candidate_sha256":fingerprint(candidate),"selector_sha256":fingerprint(selector),"order_id":selector["order_id"]}
 except (ValueError,TypeError,KeyError) as exc:result={"outcome":"invalid_proposal","selector":selector,"candidate":None,"error":v2.safe_error(exc)}
 result.update(raw_response=batch["response"],raw_response_sha256=batch["response_sha256"],catalog_sha256=model.selector.CATALOG_SHA256)
 v2.save_artifact(directory/"proposal.json",result)
 return directory,result

def evaluate_slot(root,d,g,index,record,directory,evaluate,stop):
 row={"generation":g,"index":index,"selector":record.get("selector"),"candidate_sha256":record.get("candidate_sha256"),
  "category":record["outcome"],"complete":False,"M":None,"A":None,"J":None,"evaluation_wall_s":0.}
 if record["outcome"]!="parsed":
  row.update(category=record["outcome"],evaluation_status=record["outcome"],failure_reasons=[record.get("error")])
  v2.save_artifact(directory/"proposal.json",record)
  report={"evaluation_status":row["category"],"simulation_complete":False,"validation_complete":False,"makespan_s":None,"proposal":record}
  compact=directory/"compact_rejection.json"
  if compact.exists():
   if fingerprint(reconstruct(compact))!=fingerprint(report):raise ValueError("loop_rejection_integrity")
  else:save_compact(report,None,compact)
 else:
  physical=root/"e";physical.mkdir(exist_ok=True)
  v2.save_artifact(physical/"manifest.json",read(root/"manifest.json"))
  slot=g*read(root/"manifest.json")["config"]["batch_size"]+index
  (physical/f"proposal_{slot:03d}").mkdir(exist_ok=True)
  evaluation=v2.prepare_evaluation(physical,slot,record)
  def verify_eval(path):
   verified(root);m=read(path/"manifest.json");candidate=read(path/"candidates/0000.json")
   expected={"count":1,"candidates":[{"index":0,"path":"candidates/0000.json","sha256":record["candidate_sha256"],"file_sha256":sha(path/"candidates/0000.json")}],"validator":pilot.validator_contract(),"reachability_preflight":pilot.preflight_contract(),"vlm_preregistration_sha256":sha(physical/"manifest.json"),"proposal_index":slot}
   if candidate!=record["candidate"] or fingerprint(m)!=fingerprint(expected):raise ValueError("loop_evaluation_integrity")
   return m
  with patch.object(pilot,"verified",verify_eval):state=pilot.run(evaluation,resume=(evaluation/"execution_started.json").exists(),evaluate=evaluate,stop=stop)
  if not state["finished"] and not state.get("halt_reason"):return None
  sub=read(evaluation/"results.json")["rows"][0];detail=read(evaluation/sub["source"])
  compacts=sorted((evaluation/Path(sub["source"]).parent).glob("compact_*.json"))
  meta=read(compacts[-1])["payload"]["metadata"] if compacts else {"evaluation_status":"infrastructure_error","error":detail.get("error")}
  row.update(category=model.category(meta,sub["outcome"]),evaluation_status=meta.get("evaluation_status"),
   complete=sub["outcome"]=="feasible",M=sub.get("makespan_s"),A=(sub.get("area") or {}).get("area_m2"),J=sub.get("J"),
   failure_reasons=meta.get("failure_reasons",[]),computation=meta.get("computation"),evaluation_wall_s=sub.get("wall_s"),
   evaluation_summary_sha256=sha(evaluation/sub["source"]),evaluation_root=str(evaluation.relative_to(root)),budget_accounting=sub.get("budget_accounting"))
  failure=meta.get("first_failure") or {}
  row["first_witness"]={k:failure[k] for k in ("task","action","phase","status","measured_collisions","reason","certificate") if k in failure}
  snapshot=failure.get("snapshot") or {}
  if snapshot.get("collisions"):
   from thesis.benchmarks.case2_pybullet_batch_validator import measured_issues
   row["first_witness"]["measured_collisions"]=measured_issues(snapshot)
   row["first_witness"]["unexpected"]=[{k:issue[k] for k in ("pair","category","classification","distance_m","minimum_distance_m","intersection_volume_mm3") if k in issue} for issue in snapshot["collisions"].get("unexpected",[])]
  row["first_witness"]["operation"]=meta.get("active_operation")
  row["evaluation_artifact_sha256"]={str(p.relative_to(root)):sha(p) for p in evaluation.rglob("*") if p.is_file() and p.name not in ("status.json","progress.jsonl","journal_pending.json") and not p.name.endswith(".tmp")}
  if row["category"]!="complete":row.update(complete=False,M=None,J=None)
  if row["category"]=="infrastructure_error":row.update(evaluation_status="infrastructure_error",infrastructure_error=detail.get("error"))
  if row["category"]=="search_inconclusive":
   if compacts:row["first_witness"].update(stop_feedback_v2.first_stop(compacts[-1]))
   text=" ".join(str(r) for r in row["failure_reasons"])
   row["search_stop"]="temporal_guard" if any(s in text.lower() for s in ("wall","timeout","time_limit")) else "search_or_work_quota"
 row["sealed_artifact_sha256"]={str(p.relative_to(directory)):sha(p) for p in directory.rglob("*") if p.is_file() and p.name not in ("status.json","progress.jsonl","journal_pending.json") and not p.name.endswith(".tmp")}
 atomic_json(directory/"summary.json",row)
 return row

def run(root,*,resume=False,client=None,evaluate=None,sleep_fn=time.sleep,stop=None):
 root=Path(root).resolve();manifest=verified(root);started=root/"execution_started.json";began=time.perf_counter()
 if started.exists() and not resume:raise ValueError("loop_explicit_resume_required")
 if not started.exists():atomic_json(started,{"manifest_sha256":sha(root/"manifest.json")})
 locks=root/"manager_lock";locks.mkdir(exist_ok=True);guard=Journal(locks)
 old=read(root/"results.json")
 if old["sha256"]!=fingerprint(old["payload"]):raise ValueError("loop_result_integrity")
 rows=[];generations=[];previous=[]
 old_rows={(r["generation"],r["index"]):r for r in old["payload"]["rows"]}
 def finish():
  publish(root,rows,generations)
  logs=root/"invocations";logs.mkdir(exist_ok=True);i=len(list(logs.glob("*.json")))
  atomic_json(logs/f"{i:03d}.json",{"wall_s":time.perf_counter()-began,"consumed":len(rows)})
  return rows
 with guard._writer():
  for g in range(manifest["config"]["generations"]):
   d,context=generation_context(root,g,manifest,previous);batch=generate(root,d,context,manifest,client,sleep_fn);current=[]
   for index in range(context["count"]):
    directory=d/f"proposal_{index:03d}";summary=directory/"summary.json"
    if summary.exists():
     row=read(summary);verify_seal(directory,row,root)
     if (g,index) in old_rows and row!=old_rows[(g,index)]:raise ValueError("loop_sealed_summary_changed")
    else:
     if stop and stop():return finish()
     directory,record=proposal(d,index,batch);row=evaluate_slot(root,d,g,index,record,directory,evaluate,stop)
     if row is None:return finish()
     print(json.dumps({"event":"loop_candidate_end","generation":g,"index":index,"category":row["category"],"complete":row["complete"],"J":row["J"]}),flush=True)
     if row["category"]=="infrastructure_error":
      rows.append(row);return finish()
    rows.append(row);current.append(row);publish(root,rows,generations)
   selected=model.ranked(current);summary={"generation":g,"rows_sha256":fingerprint(current),"batch_response_sha256":sha(d/"api.json"),
    "category_counts":model.feedback(current,manifest["config"]["top_k"])["category_counts"],
    "best_index":selected[0]["index"] if selected else None,"parents":[r["index"] for r in selected[:manifest["config"]["top_k"]]],
    "returned_count":batch.get("returned_count"),"reserved_slots":context["count"],"extra_returned":batch.get("extra_returned")}
   v2.save_artifact(d/"summary.json",summary);generations.append({"generation":g,"summary_sha256":sha(d/"summary.json")});previous=current
  return finish()

if __name__=="__main__":
 p=argparse.ArgumentParser(description=__doc__);p.add_argument("mode",choices=("prepare","run","resume"));p.add_argument("--root",type=Path,required=True)
 p.add_argument("--image",type=Path);p.add_argument("--image-manifest",type=Path);p.add_argument("--batch-size",type=int,default=6);p.add_argument("--generations",type=int,default=2);p.add_argument("--seed",type=int,default=7);p.add_argument("--top-k",type=int,default=2);p.add_argument("--execute-loop",action="store_true");a=p.parse_args()
 if a.mode=="prepare":print(json.dumps(prepare(a.root,a.image,a.image_manifest,batch_size=a.batch_size,generations=a.generations,seed=a.seed,top_k=a.top_k),indent=2))
 else:
  if not a.execute_loop:p.error("explicit --execute-loop required")
  print(json.dumps(run(a.root,resume=a.mode=="resume"),indent=2))
