"""Versioned VLM selector -> unchanged Case2 evaluator candidate, without repair."""
import copy,json,math
from pathlib import Path
from thesis.experiments import case2_pilot_v1 as model
from thesis.experiments import case2_vlm_protocol_v1 as v1
from thesis.benchmarks.case2_cycle_candidate import fingerprint
VERSION="case2_vlm_single_proposal_v2"
CATALOG_VERSION="case2_vlm_schedule_catalog_v2"
CATALOG=Path(__file__).resolve().parents[1]/"configs/case2_vlm_schedule_catalog_v2.json"
CATALOG_SHA256="51896147aed33af08954923bef95abf951e6719f760801f26802767260f3119a"
COUNT=1
SEEDS=(7,)
settings=v1.settings

def catalog(path=None):
 value=json.loads(Path(path or CATALOG).read_bytes());payload=dict(value);sha=payload.pop("sha256",None)
 if sha!=CATALOG_SHA256 or fingerprint(payload)!=sha:raise ValueError("VLM v2 catalog integrity")
 if value["schema"]!=CATALOG_VERSION or value["count"]!=22 or len(value["records"])!=22:raise ValueError("VLM v2 catalog version/count")
 if value["allocation"]!=model.nominal()["allocation"]:raise ValueError("VLM v2 catalog allocation")
 definition=model.load_case2_domain_definition();orders=model.orders(definition);seen=set()
 for row in value["records"]:
  schedule={"mode":"sequential_actions_v2","actions":model.actions(row["order"],definition)}
  if row["schedule"]!=schedule or row["schedule_sha256"]!=fingerprint(schedule) or row["order_id"]!="serial_"+fingerprint(schedule)[:16]:raise ValueError("VLM v2 catalog schedule")
  if tuple(row["order"]) not in orders or row["order_id"] in seen:raise ValueError("VLM v2 catalog order")
  seen.add(row["order_id"])
 if {tuple(r["order"]) for r in value["records"]}!=set(orders):raise ValueError("VLM v2 catalog coverage")
 return value

def json_value(value):
 if not isinstance(value,str):return copy.deepcopy(value)
 def unique(pairs):
  d={}
  for k,v in pairs:
   if k in d:raise ValueError("duplicate_json_key:"+k)
   d[k]=v
  return d
 def bad(s):raise ValueError("nonfinite_json:"+s)
 return json.loads(value,object_pairs_hook=unique,parse_constant=bad)

def parse(value):
 value=json_value(value);v1.exact(value,("layout","order_id"),"selector_v2")
 ids={r["order_id"] for r in catalog()["records"]}
 if type(value["order_id"]) is not str or value["order_id"] not in ids:raise ValueError("invalid_order_id")
 v1.exact(value["layout"],model.nominal()["layout"],"layout")
 for name,pose in value["layout"].items():
  v1.exact(pose,("x","y","yaw"),name)
  if any(type(v) not in (int,float) or not math.isfinite(v) for v in pose.values()):raise ValueError("finite_numeric_pose:"+name)
 return copy.deepcopy(value)

def decode(value):
 selector=parse(value);registry=catalog()
 record=next(r for r in registry["records"] if r["order_id"]==selector["order_id"])
 candidate={"schema":"case2_cycle_candidate_v2","layout":copy.deepcopy(selector["layout"]),
  "allocation":copy.deepcopy(registry["allocation"]),"schedule":copy.deepcopy(record["schedule"])}
 model.inventory_trace(candidate)
 return candidate

def response_schema():
 pose=v1.obj({a:{"type":"number"} for a in ("x","y","yaw")})
 return v1.obj({"layout":v1.obj({r:copy.deepcopy(pose) for r in model.nominal()["layout"]}),
  "order_id":v1.enum(*(r["order_id"] for r in catalog()["records"]))})

def prompt(image_manifest):
 old=v1.prompt(image_manifest);text,context=old.split("\n",1);context=json.loads(context);registry=catalog()
 text=text.replace("Propose exactly ONE Case2 electronic control box V2.1.1 assembly candidate as the JSON object in the response schema.",
  "Propose exactly ONE Case2 VLM v2 selector as the JSON object in the response schema: exactly layout and order_id, nothing else.")
 start=text.index("Keep allocation and nominal grasp variants EXACTLY as in the example.");end=text.index("Task Pn comprises",start)
 text=text[:start]+("Choose one order_id EXACTLY from the frozen catalog below. It selects the entire legal serial schedule, including all explicit HOME parking actions and exact after arrays. "
  "The deterministic v2 decoder copies the ten supplied poses without any adjustment and inserts the selected catalog schedule and fixed nominal allocation. "
  "Do not emit allocation, schedule, actions, after, scores or explanations. Do not invent an order_id. Invalid selectors and layouts consume the single proposal; there is no repair or replacement. ")+text[end:]
 text=text.replace("Return only the evaluator candidate, no score or commentary.","Return only the v2 selector with layout and order_id.")
 nominal=context.pop("nominal_candidate_example");context.pop("allowed_serial_orders")
 context["nominal_allocation"]=registry["allocation"]
 context["schedule_catalog"]={"schema":CATALOG_VERSION,"sha256":CATALOG_SHA256,"records":[{k:r[k] for k in ("order_id","order","schedule_sha256")} for r in registry["records"]]}
 context["nominal_selector_example"]={"layout":nominal["layout"],"order_id":next(r["order_id"] for r in registry["records"] if r["order"]==[a["id"] for a in nominal["schedule"]["actions"]])}
 return text+"\n"+json.dumps(context,sort_keys=True,separators=(",",":"))
