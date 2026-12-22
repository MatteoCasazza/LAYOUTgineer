"""Case2 prompt v3: retain the scene contract, omit nominal output poses.

The v2 selector, decoder, catalog, feedback, objective and physics are unchanged.
"""
import copy,json,hashlib
from thesis.experiments import case2_vlm_loop_v1 as legacy
selector=legacy.selector
VERSION="case2_vlm_batch_refinement_prompt_v3"
PROMPT_VERSION="case2_prompt_v3_no_nominal_pose_example"
schema=legacy.schema
category=legacy.category
eligible=legacy.eligible
ranked=legacy.ranked
feedback=legacy.feedback
MARKER="\n\nREFINEMENT_CONTEXT_JSON\n"

def baseline(image_manifest):
 nominal=selector.model.nominal()
 order=[a["id"] for a in nominal["schedule"]["actions"]]
 record=next(r for r in selector.catalog()["records"] if r["order"]==order)
 return {"id":"case2_nominal_v2","role":"comparison_reference_only; not an output example, privileged parent or instruction to reproduce",
  "candidate_sha256":selector.fingerprint(nominal),"input_config_sha256":hashlib.sha256(selector.model.NOMINAL.read_bytes()).hexdigest(),
  "reference_order_id":record["order_id"],"M0_s":selector.model.M0,"A0_m2":selector.model.A0,
  "initial_scene_image_sha256":image_manifest["image_sha256"]}

def policy():
 return {"version":PROMPT_VERSION,"removed_fields":[f"nominal_selector_example.layout.{resource}.{axis}" for resource in selector.model.nominal()["layout"] for axis in ("x","y","yaw")],
  "removed_numeric_pose_values":30,"minimum_distance_from_nominal":None,
  "nominal_candidate_validity":"same parser, domain and physical validator as every candidate; identical proposals measured and counted",
  "feedback":"Actual selectors returned in the previous generation remain verbatim in feedback, including nominal if proposed; no artificial suppression",
  "unchanged":["image PNG bytes","22-order catalog","selector schema and decoder","allocation and parking","model settings","validator and budgets","M0/A0 and unclamped J"]}

def prompt(image_manifest,count,generation,previous=None):
 old=legacy.prompt(image_manifest,count,generation,previous)
 base,refinement=old.split(MARKER,1);text,context=base.split("\n",1);context=json.loads(context);refinement=json.loads(refinement)
 example=context.pop("nominal_selector_example")
 if set(example)!={"layout","order_id"} or len(example["layout"])!=10:raise ValueError("v3_source_prompt_contract_changed")
 context["prompt_version"]=PROMPT_VERSION
 context["baseline_reference"]=baseline(image_manifest)
 context["resource_names"]=list(selector.model.nominal()["layout"])
 table=next(o for o in image_manifest["physical_objects"] if o["name"]=="table")
 fixture=next(o for o in image_manifest["physical_objects"] if o["name"]=="assembly_fixture")
 context["fixed_geometry"]={"table_dimensions_m":table["geometry"]["dimensions"],
  "table_top_world_z_m":table["world_transform"][2][3]+table["geometry"]["dimensions"][2]/2,
  "source_frame_world_z_m":{name:t[2][3] for name,t in image_manifest["task_frames"]["sources"].items()},
  "base_frame_world_z_m":{r+"_base":b["T_world_candidate"][2][3] for r,b in image_manifest["base_checks"].items()},
  "fixture_frame_world_z_m":fixture["world_transform"][2][3],"fixture_geometry_local_m":copy.deepcopy(fixture["geometry"])}
 context["frame_contract"]={"origin":"existing world frame of the unchanged scene; Z up, metres, yaw CCW radians",
  "variables":"Only resource world x,y,yaw are proposed. Source-local and fixture-local CAD, grasp and place transforms are fixed and rigidly materialized by the existing evaluator.",
  "fixed":"Resource frame heights, non-variable roll/pitch, tool transforms, HOME joint configurations, CAD and tolerances remain defined by the immutable evaluator inputs.",
  "image":"The unchanged PNG depicts the nominal initial scene. It contains no printed XY/yaw values; it is not a view of a newly proposed layout."}
 text+=" No nominal XY/yaw output example is provided. The baseline identifiers and objective references are for comparison only. There is NO required displacement or distance from the nominal layout: an identical candidate is valid if the unchanged domain and physical checks pass, and is simply measured and counted."
 refinement["rules"]=[r for r in refinement["rules"] if not r.startswith("Propose distinct candidates and meaningful")]
 refinement["rules"].append("Explore layout and order within the declared domain. No minimum perturbation, diversity threshold or anti-copy rejection applies. Identical nominal layouts and duplicate proposals remain valid inputs, counted and independently evaluated; no trajectory reuse.")
 return text+"\n"+json.dumps(context,sort_keys=True,separators=(",",":"))+MARKER+json.dumps(refinement,sort_keys=True,separators=(",",":"))
