"""Canonical evidence facade for fixed-reference v1.
Same preregistered lexicographic rule; recognize native report field names.
No changes to the pinned physical pilot, decoder or historical results.
"""
import copy
from unittest.mock import patch
from thesis.experiments import fixed_reach_layout_v1 as core
VERSION="fixed_reach_native_evidence_normalization_v2"
SELECTION_VERSION=core.SELECTION_VERSION
METHODS=core.METHODS
decode,parse,schema,consume_batch=core.decode,core.parse,core.schema,core.consume_batch
_rank=core.evidence_rank

def canonical(row):
    out=copy.deepcopy(row);r=out.get("result",out)
    status=r.get("native_evaluation_status") or r.get("evaluation_status")
    if status=="unresolved":r["category"]="geometry_unresolved"
    elif status=="search_inconclusive":r["category"]="search_inconclusive"
    stop=r.get("first_stop") or r.get("diagnostic_first_stop")
    if stop:
        wp=stop.get("waypoint") or stop.get("phase") or stop.get("last_attempted_phase")
        if wp:
            stop["waypoint"]=wp
            stop["waypoint_source"]="existing waypoint/phase/last_attempted_phase; no inferred endpoint success"
        r["first_stop"]=stop
    r["evidence_normalization_version"]=VERSION
    return out

def evidence_rank(row):
    return _rank(canonical(row))

def ordered(rows):
    # Reuse unchanged complete-J / incomplete lexicographic rule.
    with patch.object(core,"evidence_rank",evidence_rank):
        return core.ordered([canonical(r) for r in rows])

def feedback(method,rows):
    canonical_rows=[canonical(r) for r in rows]
    with patch.object(core,"evidence_rank",evidence_rank):
        value=core.feedback(method,canonical_rows)
    value["evidence_normalization_version"]=VERSION
    return value

def propose(method,seed,index,generation=0,parents=None):
    with patch.object(core,"evidence_rank",evidence_rank):
        value=core.propose(method,seed,index,generation,[canonical(r) for r in parents] if parents else parents)
    value["operator_trace"]["evidence_normalization_version"]=VERSION
    return value

def prompt(method,generation=0,prior=None):
    text=core.prompt(method,generation,prior)
    return ("Native-evidence normalization "+VERSION+
        ": phase evidence includes recorded last_attempted_phase; this is a blocked/attempted phase, not a passed phase. "
        "Native unresolved means geometry_unresolved, separately from collision and search-inconclusive. "
        "The preregistered lexicographic progress rule is unchanged.\n")+text

def contract():
    value=core.contract()
    value["evidence_normalization_version"]=VERSION
    value["decoder_changed"]=False
    value["ranking_rule_changed"]=False
    return value
