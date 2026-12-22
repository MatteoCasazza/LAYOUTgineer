"""Own-history iterative protocol; base/RCP share all instructions and categories."""
import copy
import json
from thesis.experiments import case2_vlm_prompt_v4 as legacy
from thesis.experiments import case2_vlm_rcp_block_v2 as rcp
VERSION="case2_own_history_iterative_v2"

def feedback(rows,top_k):
    value=legacy.feedback(rows,top_k)
    value["source"]="own_immediately_previous_generation_only"
    selected=legacy.ranked(rows)
    value["best"]=copy.deepcopy(value["parents"][0]) if selected and value["parents"] else None
    for item,row in zip(value["outcomes"],rows):
        for key in ("domain_failure_details","duplicate_of","cache_status","physics_attempted","physics_executed","physics_rerun","cache_key"):
            item[key]=copy.deepcopy(row.get(key))
    value["observed_reasons"]=[{"generation":r["generation"],"index":r["index"],"category":r["category"],
      "task":(r.get("first_witness") or {}).get("task"),
      "action":(r.get("first_witness") or {}).get("action"),
      "phase":(r.get("first_witness") or {}).get("phase",(r.get("first_witness") or {}).get("last_attempted_phase")),
      "reason":(r.get("first_witness") or {}).get("reason"),"failure_reasons":r.get("failure_reasons",[]),
      "domain_failure_details":r.get("domain_failure_details",[])} for r in rows]
    value["interpretation"]["duplicates"]="Every returned candidate consumes its own slot. duplicate_of is provenance, not replacement. A cache hit reuses only verified deterministic evidence; timeout/search-inconclusive outcomes are never automatically reused."
    return value

class Protocol:
    __file__=__file__
    selector=legacy.selector
    schema=staticmethod(legacy.schema)
    category=staticmethod(legacy.category)
    eligible=staticmethod(legacy.eligible)
    ranked=staticmethod(legacy.ranked)
    feedback=staticmethod(feedback)
    baseline=staticmethod(legacy.baseline)
    MARKER=legacy.MARKER
    def __init__(self,method):
        if method not in ("base","rcp"):raise ValueError("iterative_method")
        self.method=method
        self.VERSION=VERSION+"_"+method
        self.PROMPT_VERSION="case2_prompt_own_history_v2"+("_RCP" if method=="rcp" else "")
    def policy(self):
        return {"version":self.PROMPT_VERSION,"feedback":"own previous generation only; same structure, categories, best rule",
          "best":"minimum J among complete verified cycles only; null if none", "slot":"each returned selector counts, including duplicates",
          "RCP":rcp.policy() if self.method=="rcp" else None}
    def prompt(self,image_manifest,count,generation,previous=None):
        original=legacy.prompt(image_manifest,count,generation,previous)
        prefix,tail=original.split(self.MARKER,1)
        rules={"version":VERSION,"feedback_scope":"Only your OWN immediately previous generation; never the other method's proposals or a shared pool.",
          "best_rule":"best=null and parents=[] when no complete cycle exists. Explain observed task/action/phase/reason; do not call exhausted search or timeout physically impossible.",
          "novelty":"Use the observed failure reasons when refining; seek meaningful changes. Repetitions are allowed and counted, never repaired or replaced. A duplicate is not a new geometric finding.",
          "accounting":"Each candidate entry in a Gemini batch is one consumed proposal slot; API requests/transport attempts are recorded separately. Cache provenance does not erase a proposal."}
        common=prefix+"\n\nITERATIVE_PROTOCOL_V2_JSON\n"+json.dumps(rules,sort_keys=True,separators=(",",":"))
        if self.method=="rcp":common+=rcp.START+json.dumps(rcp.block(),sort_keys=True,separators=(",",":"))+rcp.END
        return common+self.MARKER+tail
