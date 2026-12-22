"""Prompt-only v4: make the existing geometric domain explicit, without repair."""
import json
from itertools import combinations
from thesis.experiments import case2_vlm_prompt_v3 as legacy
selector=legacy.selector
VERSION="case2_vlm_batch_refinement_prompt_v4"
PROMPT_VERSION="case2_prompt_v4_explicit_footprint_contract"
MARKER=legacy.MARKER
schema=legacy.schema
category=legacy.category
eligible=legacy.eligible
ranked=legacy.ranked
feedback=legacy.feedback
baseline=legacy.baseline


def policy():
 value=legacy.policy()
 value.update(version=PROMPT_VERSION,geometry_source="unchanged Case2 domain footprints and table bounds",
  geometry_change="explicit interpretation/formulas only; no new bounds, margins, exclusions or repairs",
  footprint_minimum_clearance_m=None,validator_boundary_tolerance_m=0,inter_resource_roundoff_rule="case2_sat_roundoff_v1: shared-origin unit-axis SAT, 8 ULP bound; no fixed metric tolerance")
 return value


def geometry_contract(context):
 names=context["resource_names"]
 return {"source":"footprints_local_m and table_bounds_m above are authoritative; not the visual silhouette or resource origins alone",
  "units":"metres; length and width are FULL dimensions, not half extents; x,y are LOCAL rectangle-centre offsets relative to the proposed resource frame",
  "local_rectangle_corners":"(u,v)=(box.x +/- box.length/2, box.y +/- box.width/2), all four sign combinations",
  "world_corner_transform":"X=pose.x+cos(pose.yaw)*u-sin(pose.yaw)*v; Y=pose.y+sin(pose.yaw)*u+cos(pose.yaw)*v",
  "world_rectangle_center":"(pose.x,pose.y)+R(pose.yaw)*(box.x,box.y); rotate offsets as well as rectangle axes",
  "resource_footprint":"UNION of every rectangle listed for that resource, for ALL resources including the two Fanuc mounting rectangles and all fixture components; rectangles of the SAME resource may overlap",
  "rectangle_counts":{name:len(context["footprints_local_m"][name]) for name in names},
  "table_polygon_m":[[context["table_bounds_m"]["x"][i],context["table_bounds_m"]["y"][j]] for i,j in ((0,0),(1,0),(1,1),(0,1))],
  "containment":"Every world corner of EVERY component must satisfy xmin <= X <= xmax and ymin <= Y <= ymax. A centre inside the table is insufficient.",
  "pair_scope":"All 45 unordered DISTINCT resource pairs, including source-source, source-fixture, bases-sources, bases-fixture and base-base; not just resources used in the next action",
  "resource_pairs":[list(pair) for pair in combinations(names,2)],
  "non_overlap":"For EACH rectangle pair across two distinct resources, the separating-axis test must find at least one separating or touching axis. Use normals to both rectangles' edges; projections [a_min,a_max] and [b_min,b_max] are separated when a_max <= b_min OR b_max <= a_min. Strict overlap on ALL axes is rejected.",
  "boundary_semantics":"Table containment remains inclusive and exact. Inter-resource SAT uses Case2-only case2_sat_roundoff_v1: common-origin unit-axis projections, overlap <= 8 ULPs of input coordinates/projections treated as numerical boundary contact. No fixed metric tolerance, rounding/snapping of proposals or automatic repair. Positive overlap beyond that roundoff bound on all axes is rejected; 25 mm is never numerical contact.",
  "clearance":"No added mandatory clearance or minimum distance from nominal. Positive separation may be chosen within the same domain; no threshold is imposed and no proposal is changed after response.",
  "scope_limit":"This preliminary XY geometry is not proof of robot reachability, collision-free 3D motion or qualified release. The unchanged physical validator alone decides those; a search limit does not prove physical impossibility."}


def prompt(image_manifest,count,generation,previous=None):
 old=legacy.prompt(image_manifest,count,generation,previous)
 base,refinement=old.split(MARKER,1);text,encoded=base.split("\n",1);context=json.loads(encoded)
 context["prompt_version"]=PROMPT_VERSION
 context["geometric_domain_contract"]=geometry_contract(context)
 text+=" Interpret the geometric inputs using geometric_domain_contract below before proposing. Apply all resource-component containment and cross-resource non-overlap rules, without modifying, repairing or resampling a returned proposal. No additional distance from the baseline or mandatory clearance is introduced."
 return text+"\n"+json.dumps(context,sort_keys=True,separators=(",",":"))+MARKER+refinement
