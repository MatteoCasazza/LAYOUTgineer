"""Extract first uncompleted action from verified compact tails, offline only."""
import json
from pathlib import Path
from thesis.benchmarks import case2_cycle_checkpoint_v2 as store
from thesis.benchmarks.case2_cycle_candidate import fingerprint
VERSION="case2_first_stop_feedback_v2"


def first_stop(path):
    path=Path(path);env=json.loads(path.read_bytes());payload=env["payload"]
    if fingerprint(payload)!=env.get("sha256"):raise ValueError("stop_feedback_compact_integrity")
    meta=payload["metadata"];failure=meta.get("first_failure") or {};active=meta.get("active_operation") or {}
    stop={k:failure[k] for k in ("task","action","phase","reason","status") if failure.get(k) is not None}
    if isinstance(active,dict):
        for key in ("task","action","phase"):
            if key not in stop and active.get(key) is not None:stop[key]=active[key]
    reasons=meta.get("failure_reasons") or []
    if "reason" not in stop and reasons:stop["reason"]=reasons[0]
    stop.setdefault("status",meta.get("evaluation_status"))
    def tail(field):
        desc=payload["fields"].get(field,{})
        for ref in desc.get("tail",[]):
            chunk=json.loads(store._verify(path,ref).read_bytes())
            if chunk.get("field")!=field:raise ValueError("stop_feedback_tail_field")
            yield from chunk["rows"]
    failed=next((row for row in tail("actions") if row.get("status") not in (None,"pass")),None)
    if failed:
        stop.setdefault("action",failed["id"])
        if failed.get("kind")=="task":stop.setdefault("task",failed.get("task",failed["id"]))
        stop["action_status"]=failed.get("status")
    # Portfolio tails are the failed action's speculative history, not a
    # completed-task claim. Do not decode archived successful motion evidence.
    for portfolio in tail("branch_portfolios"):
        search=portfolio.get("search") or {}
        if search.get("status") not in ("timeout","path_search_exhausted","incomplete","ik_not_found"):continue
        task=portfolio.get("task",search.get("task"))
        if stop.get("task") and task!=stop["task"]:continue
        if task:stop.setdefault("task",task)
        if search.get("reason"):stop.setdefault("reason",search["reason"])
        reason=stop.get("reason","")
        if isinstance(reason,str) and reason.startswith("phase_") and ":" in reason:
            stop.setdefault("phase",reason.rsplit(":",1)[1])
        visits=search.get("visits") or []
        if visits:
            last=visits[-1]
            method=last.get("phase")
            if method in ("RRT","direct"):stop["search_method"]=method
            phase=last.get("stage")
            if phase is None and method in ("pre_grasp","grasp","retreat_pick","pre_place","place","retreat_place"):
                phase=method
            if phase:
                stop["last_attempted_phase"]=phase
                if last.get("reason")==stop.get("reason"):
                    stop.setdefault("phase",phase)
        stop["source"]="verified compact action/portfolio tails; speculative prefixes remain uncommitted"
        break
    return stop
