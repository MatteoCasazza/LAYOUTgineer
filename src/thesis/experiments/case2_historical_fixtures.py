"""Pinned diagnostic data v1, for offline assertions only. Never a resume API.

Historical implementation hashes describe the recorded run, not current code.
Executable checkpoint loaders retain their strict runtime provenance checks.
"""
import copy, hashlib, json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3]
CATALOG={
 "p1_release_retreat_p2_pregrasp_verified.json":"b3584ebd61e1e5ab2ed8b3a157061abcca37145f576009b92aef8c6819121381",
 "p2_from_verified_pregrasp_seed7.json":"69f7d14ab7031de5915ebbe2f3a3692462daeb66b0c1cfc2fbc3c2e83958733e",
 "p2_direct_general_pair_CAD_seed7.json":"24c18737d396040abb544f82dfb456a70a6dc2a8de703c19d62928301a51d5a8"}
VERSION="case2_diagnostic_data_v1_read_only"

def load_archive(*,version=VERSION,root=None):
 if version!=VERSION:raise ValueError("unsupported historical fixture version")
 directory=Path(root) if root else ROOT/"results/case2/cycle_v2"
 reports=[];protected={}
 for name,sha in CATALOG.items():
  path=directory/name
  if hashlib.sha256(path.read_bytes()).hexdigest()!=sha:raise ValueError("historical fixture SHA256 mismatch:"+name)
  source=json.loads(path.read_bytes());reports.append(source);protected[str(path)]=sha
  # Assets must still match. Code is recorded provenance, never certified as
  # compatible with this runtime, and these reports cannot be passed to resume.
  for key,expected in source["input_sha256"].items():
   if key.replace("\\","/").startswith("assets/"):
    if hashlib.sha256((ROOT/key).read_bytes()).hexdigest()!=expected:raise ValueError("historical asset mismatch:"+key)
  if not source["protected_inputs_unchanged"] or source.get("cycle_complete",False):raise ValueError("historical fixture invariants")
 a,b,c=reports
 if any(r["candidate"]!=a["candidate"] or r["timing_profile"]!=a["timing_profile"] for r in reports):raise ValueError("mixed historical chain")
 if a["variant"]!="case2_cycle_v2" or a["seed"]!=7 or a["status"]!="pass_partial_diagnostic":raise ValueError("historical prefix")
 state=b["state"];edge=b["connections"][-1]
 if (b["status"]!="path_search_exhausted" or state!=b["steps"][-1]["before"] or edge["from"]!="pre_place" or edge["to"]!="place" or edge["task"]!="P2"
     or state["robots"]["Fanuc"]["stage"]!="pre_place" or state["parts"]["P1"]!=a["state"]["parts"]["P1"]):raise ValueError("historical pre_place")
 if (c["status"]!="pass_direct_before_release" or len(c["samples"])!=11 or any(s["status"]!="pass" for s in c["samples"])
     or c["release_executed"] or c["state"]["robots"]["Fanuc"]["stage"]!="place"):raise ValueError("historical carried PLACE")
 for r in (b,c):
  s=r["state"]
  if (s["robots"]["Fanuc"]["holding"]!="P2" or not s["robots"]["Fanuc"]["tool_closed"] or s["parts"]["P2"]["phase"]!="carried"
      or s["inventory"]["P2"]!="source" or s["inventory"]["P1"]!="installed_goal" or r["inventory_transitions"]
      or s["parts"]["P1"]!=a["state"]["parts"]["P1"] or s["robots"]["UR5e"]!=a["state"]["robots"]["UR5e"]):raise ValueError("historical inventory continuity")
 return copy.deepcopy(reports),protected

def archived_pre_place_v1():
 (_,source,_),protected=load_archive()
 return source,copy.deepcopy(source["state"]),source["connections"][-1],protected,source["timing_profile"]

def archived_place_v1():
 (_,previous,source),protected=load_archive()
 order=[b[0] for b in source["candidate"]["schedule"]["batches"] if len(b)==1]
 task=order[order.index("P2")+1]
 grasp=next(e for e in previous["events"] if e["task"]=="P2" and e["event"]=="grasp" and e["status"]=="pass")
 retreat=next(s["selected_branch"] for s in previous["steps"] if s["kind"]=="edge" and s["stage"]=="pre_place")
 return source,copy.deepcopy(source["state"]),grasp["after"],retreat,task,source["candidate"]["allocation"][task],protected,source["timing_profile"]
