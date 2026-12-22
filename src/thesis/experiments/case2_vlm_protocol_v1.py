"""Case2 VLM proposal contract. Pure parsing; no repair, selection or physics."""
import copy, json, math
from dataclasses import asdict
from thesis.experiments import case2_pilot_v1 as model
from thesis.experiments.industrial_kitting_protocol import PILOT_PROTOCOL
from thesis.benchmarks.case2_cycle_candidate import fingerprint
VERSION="case2_vlm_three_proposals_v1"
COUNT=3
SEEDS=(7,8,9)

def settings():
 return {k:copy.deepcopy(PILOT_PROTOCOL["methods"]["vlm"][k]) for k in ("model","temperature","api_max_attempts","api_retry_seconds")}

def obj(properties):return {"type":"object","properties":properties,"required":list(properties)}
def enum(*values):return {"type":"string","enum":list(values)}
def response_schema():
 n=model.nominal();ids=list(model.precedence())
 pose=obj({a:{"type":"number"} for a in ("x","y","yaw")})
 common={"id":enum(*ids),"after":{"type":"array","items":enum(*ids)}}
 task=obj({**common,"kind":enum("task"),"task":enum(*n["allocation"])})
 parking=obj({**common,"kind":enum("parking"),"robot":enum("UR5e","Fanuc"),"target":enum("HOME")})
 return obj({"schema":enum("case2_cycle_candidate_v2"),
  "layout":obj({r:copy.deepcopy(pose) for r in n["layout"]}),
  "allocation":obj({t:obj({k:enum(v) for k,v in a.items()}) for t,a in n["allocation"].items()}),
  "schedule":obj({"mode":enum("sequential_actions_v2"),"actions":{"type":"array","minItems":10,"maxItems":10,"items":{"anyOf":[task,parking]}}})})

def exact(value,keys,label):
 if type(value) is not dict or set(value)!=set(keys):raise ValueError("schema_keys:"+label)

def parse(value):
 if isinstance(value,str):
  def unique(pairs):
   d={}
   for k,v in pairs:
    if k in d:raise ValueError("duplicate_json_key:"+k)
    d[k]=v
   return d
  value=json.loads(value,object_pairs_hook=unique,parse_constant=lambda s:(_ for _ in ()).throw(ValueError("nonfinite JSON:"+s)))
 n=model.nominal();exact(value,n,"candidate");exact(value["layout"],n["layout"],"layout")
 for resource,pose in value["layout"].items():
  exact(pose,("x","y","yaw"),resource)
  if any(type(v) not in (int,float) or not math.isfinite(v) for v in pose.values()):raise ValueError("finite_numeric_pose:"+resource)
 exact(value["allocation"],n["allocation"],"allocation")
 for task,assignment in value["allocation"].items():exact(assignment,n["allocation"][task],"allocation:"+task)
 exact(value["schedule"],("mode","actions"),"schedule")
 if type(value["schedule"]["actions"]) is not list:raise ValueError("actions_array")
 for row in value["schedule"]["actions"]:
  keys=("id","kind","after","task") if row.get("kind")=="task" else ("id","kind","after","robot","target")
  exact(row,keys,"action")
  if type(row["after"]) is not list or any(type(v) is not str for v in row["after"]):raise ValueError("after_array")
 model.inventory_trace(value)
 # Coordinates outside the domain remain parsed proposals; preflight rejects
 # them separately and they consume their slot without physical scene creation.
 return copy.deepcopy(value)

def prompt(image_manifest):
 d=model.load_case2_domain_definition();n=model.nominal()
 n["schedule"]["actions"]=model.actions([r["id"] for r in n["schedule"]["actions"]])
 context={"table_bounds_m":{"x":list(d.table_bounds[:2]),"y":list(d.table_bounds[2:])},
  "yaw_domain_rad":"[-pi, pi)","footprints_local_m":{name:[asdict(b) for b in boxes] for name,boxes in d.footprints},
  "product_predecessors":dict(d.predecessors),"augmented_action_predecessors":{k:sorted(v) for k,v in model.precedence(d).items()},
  "allowed_serial_orders":[list(o) for o in model.orders(d)],"nominal_candidate_example":n,
  "image":{"sha256":image_manifest["image_sha256"],"render_version":image_manifest["render_version"],"cameras":image_manifest["cameras"]}}
 return ("Propose exactly ONE Case2 electronic control box V2.1.1 assembly candidate as the JSON object in the response schema. "
  "The attached PNG shows two unannotated views of the SAME actual nominal initial scene, not an optimized solution: UR5e with Hand-E, Fanuc CRX-10iA/L with vacuum tool, P0 installed on the fixture, P1-P7 at their sources, both robots HOME and tools off/open. "
  "Axes and all coordinates are WORLD metres, yaw radians CCW about world Z. Views are perspective and top, with cameras specified below. "
  "All ten resources (two bases, seven source frames, assembly fixture) have variable x,y,yaw over the declared table/domain. Heights and roll/pitch are fixed. Source yaw rigidly moves the part and pick frames; fixture yaw rigidly moves P0, fixture, all goal and place frames; base yaw moves the robot base and its FK/IK frame. "
  "Every rotated footprint rectangle must lie within the table; distinct resource footprints must not overlap. Rectangles at local x,y rotate with their resource; the fixture footprint is a UNION, not a replacement bounding rectangle. "
  "Keep allocation and nominal grasp variants EXACTLY as in the example. Choose any listed legal SERIAL action order, each action exactly once, no parallelism. Explicit parking must retain its augmented DAG precedences and HOME/open/empty target. For each action set after to the sorted UNION of its augmented_action_predecessors and the immediately previous serial action, or no previous action for the first. "
  "Task Pn comprises fresh IK/search and validated approach, grasp, attached transport, descent, exact-goal release, dwell and retreat; installed predecessors persist. Both robots, tools, pieces and environment are checked throughout, including the passive robot. Parking requires a newly searched and replayed path to HOME. No collision exemptions, tolerance relaxation, trajectory reuse, invented joints, repair or replacement. The evaluator alone determines feasibility. "
  "Existing TaskFrontierPolicy v2, equivalent Fanuc targets, exact-release contact/CAD and checkpoint v2 rules are unchanged; planning seed 7, edge 120s, task 600s, candidate 1800s. "
  "Exploratory objective ONLY for a complete cycle is J=0.5*M/88.982300522 + 0.5*A/1.286034758, no clamping; A is enclosing XY area of all rotated resource footprints. Prefer a plausible reachable layout with low J, using visual and numeric context. Invalid, colliding and inconclusive proposals still count; there will be no corrective feedback or resampling. Return only the evaluator candidate, no score or commentary.\n"+json.dumps(context,sort_keys=True,separators=(",",":")))
