"""Versioned common feedback supplement. Verified immutable evidence, no IK/physics."""
import copy
from pathlib import Path
import stop_feedback_v2 as previous
VERSION = "case2_no_visit_endpoint_feedback_v4"


def enrich(arm, row, value, engine):
    value = copy.deepcopy(value)
    if not row.get("evaluation_root"):
        return value
    files = sorted((Path(arm)/row["evaluation_root"]).glob("0000_*/compact_*.json"))
    if not files:
        return value
    path = files[-1]
    envelope = engine.read(path)
    if engine.fingerprint(envelope["payload"]) != envelope["sha256"]:
        raise ValueError("endpoint_feedback_compact_integrity")
    data = envelope["payload"]
    if data["metadata"]["candidate_sha256"] != row["candidate_sha256"]:
        raise ValueError("endpoint_feedback_candidate_integrity")
    proofs = value.setdefault("evidence_sha256", {})
    proofs[str(path.resolve())] = engine.sha(path)
    def tail(field):
        for ref in data["fields"].get(field, {}).get("tail", []):
            obj = path.parent/"objects"/(ref["sha256"]+".json")
            if engine.sha(obj) != ref["sha256"]:
                raise ValueError("endpoint_feedback_object_integrity")
            chunk = engine.read(obj)
            if chunk["field"] != field:
                raise ValueError("endpoint_feedback_field_integrity")
            proofs[str(obj.resolve())] = ref["sha256"]
            yield from chunk["rows"]
    stop = value.setdefault("first_witness", {})
    task = stop.get("task")
    searches = [p["search"] for p in tail("branch_portfolios")
                if p.get("task", (p.get("search") or {}).get("task")) == task]
    if not searches or any(s.get("visits") for s in searches):
        return value
    audits = [a for a in tail("joint_target_generation") if a.get("task") == task]
    audit = next((a for a in audits if a.get("stage") == "pre_grasp" and a.get("accepted") == 0), None)
    if audit is None:
        return value
    if not stop.get("phase") and not stop.get("last_attempted_phase"):
        stop["phase"] = audit["stage"]
        stop["waypoint_evidence"] = "joint_target_generation:no_visits"
    text = " ".join(str(x) for x in [row.get("category"), row.get("evaluation_status"), stop.get("reason"), *row.get("failure_reasons", [])]).lower()
    timed = any(token in text for token in ("timeout", "wall_time", "time_guard", "temporal_guard"))
    detail = {k: audit.get(k) for k in ("robot", "task", "stage", "IK_trials", "proposed", "duplicates", "FK_checks", "FK_rejected", "accepted", "complete")}
    detail.update(version=VERSION, no_search_visits=True, endpoint_collision_checks=0,
        first_measured_endpoint_collision=None,
        stop_kind="time_guard" if timed else "zero_FK_qualified_candidates",
        interpretation="No FK-qualified candidate among examined trials; no endpoint collision was tested. Search remains inconclusive; no impossibility certificate.")
    value["endpoint_generation"] = detail
    return value
