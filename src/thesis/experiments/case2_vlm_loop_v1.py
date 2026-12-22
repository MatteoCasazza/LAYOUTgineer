"""Batch/refinement semantics for Case2. No physics and no API calls here."""
import copy,json,math
from collections import Counter
from thesis.experiments import case2_vlm_protocol_v2 as selector
VERSION="case2_vlm_batch_refinement_loop_v1"

def schema(count):
 if type(count) is not int or count<1:raise ValueError("batch_size")
 return selector.v1.obj({"candidates":{"type":"array","minItems":count,"maxItems":count,"items":selector.response_schema()}})

def category(metadata,outcome):
 status=metadata.get("evaluation_status",outcome)
 if outcome=="invalid_proposal":return "invalid_proposal"
 if outcome=="infrastructure_error" or metadata.get("error") or status=="configuration_error":return "infrastructure_error"
 if status=="out_of_domain":return "out_of_domain"
 if status=="reachability_rejected":return "reachability_rejected"
 if outcome=="feasible" and status=="pass" and metadata.get("simulation_complete") and metadata.get("validation_complete"):return "complete"
 failure=metadata.get("first_failure") or {}
 evidence=list(failure.get("measured_collisions",[]))
 snapshot=failure.get("snapshot") or {}
 if status=="collision" and snapshot.get("collisions"):
  from thesis.benchmarks.case2_pybullet_batch_validator import measured_issues
  if measured_issues(snapshot):return "measured_collision"
 def measured(row):
  distance=row.get("distance_m",row.get("minimum_distance_m"));volume=row.get("intersection_volume_mm3")
  return (type(distance) in (int,float) and math.isfinite(distance) and distance<0) or (row.get("reliable") is True and type(volume) in (int,float) and volume>0)
 if status=="collision" and any(measured(row) for row in evidence if isinstance(row,dict)):return "measured_collision"
 if status in ("unresolved","geometry_unresolved","collision"):return "geometry_unresolved"
 if status=="contact_geometry_mismatch":return "unqualified_contact"
 if status in ("timeout","incomplete","path_search_exhausted","ik_not_found","execution_interrupted"):return "search_inconclusive"
 return "other_failure"

def eligible(row):
 return row.get("complete") is True and row.get("category")=="complete" and all(type(row.get(k)) in (int,float) and math.isfinite(row[k]) for k in ("M","A","J"))

def ranked(rows):return sorted((r for r in rows if eligible(r)),key=lambda r:(r["J"],r["generation"],r["index"]))

def feedback(rows,top_k):
 parents=ranked(rows)[:top_k]
 def compact(r):
  return {k:copy.deepcopy(r.get(k)) for k in ("generation","index","candidate_sha256","selector","category","evaluation_status","failure_reasons","first_witness","computation","search_stop","infrastructure_error","M","A","J")}
 value={"source":"immediately_previous_generation_only","category_counts":dict(Counter(r["category"] for r in rows)),
  "parents":[compact(r) for r in parents],"outcomes":[compact(r) for r in rows],
  "no_complete_parent":not parents,
  "interpretation":{"out_of_domain":"Resource footprint/table or declared parameter-domain rejection.",
   "measured_collision":"Terminal collision with a measured penetration or reliable positive CAD intersection witness.",
   "geometry_unresolved":"Conservative geometry query unresolved; physical rejection not established.",
   "search_inconclusive":"Search/IK/work quota or temporal guard reached; feasibility remains undetermined.",
   "unqualified_contact":"Release contact did not satisfy the existing qualification policy.",
   "infrastructure_error":"Infrastructure failure; no physical feasibility conclusion."}}
 if any(r["category"]=="reachability_rejected" for r in rows):
  value["interpretation"]["reachability_rejected"]="Certified violation of the necessary UR5e/P3/pre_grasp algebraic condition in the pinned model; no physical search run, not a timeout or measured collision. See the numeric certificate."
 return value

def prompt(image_manifest,count,generation,previous=None):
 base=selector.prompt(image_manifest)
 base=base.replace("Propose exactly ONE Case2 VLM v2 selector as the JSON object in the response schema: exactly layout and order_id, nothing else.",
  f"Generate batch {generation}: return exactly {count} Case2 v2 selectors in the candidates array of the response schema. Each selector has exactly layout and order_id.")
 base=base.replace("Invalid selectors and layouts consume the single proposal; there is no repair or replacement.","Every returned invalid selector consumes its proposal slot; no repair, substitution or rejection resampling.")
 base=base.replace("Invalid, colliding and inconclusive proposals still count; there will be no corrective feedback or resampling.","Invalid, colliding and inconclusive proposals still count. Only later generations receive recorded feedback; no automatic repair or resampling.")
 base=base.replace("Return only the v2 selector with layout and order_id.","Return only the object with the candidates array; each entry contains layout and order_id.")
 refinement={"generation":generation,"requested_count":count,"previous_generation":previous,
  "rules":["Use only complete cycles from the immediately previous generation as parents, ranked by J.",
   "When no complete parent exists, explore from the declared domain and recorded inconclusive/rejected examples; do not invent a parent.",
   "A search timeout is not evidence of physical infeasibility. Distinguish measured collision, unresolved geometry and search limits.",
   "Propose distinct candidates and meaningful XY/yaw/order changes. Duplicates, if returned, remain counted and evaluated; no trajectory reuse.",
   "Do not automatically reinsert the global best. All generations use the identical immutable initial-scene PNG, not an image of the proposed layout."]}
 return base+"\n\nREFINEMENT_CONTEXT_JSON\n"+json.dumps(refinement,sort_keys=True,separators=(",",":"))
