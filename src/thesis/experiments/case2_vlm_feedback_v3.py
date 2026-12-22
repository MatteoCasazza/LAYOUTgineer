"""Compact measured feedback v3. Offline evidence only; no validator imports."""
import copy
import hashlib
import json
import math
from collections import Counter
from pathlib import Path
from thesis.experiments import case2_vlm_iterative_v2 as previous

VERSION = "case2_compact_measured_feedback_v3"
PROMPT_VERSION = "case2_own_history_measured_continuation_v1"
STAGES = ("pre_grasp", "grasp", "retreat_pick", "pre_place", "place", "retreat_place")
MAX_FEEDBACK_BYTES = 32768


def fingerprint(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()).hexdigest()


def file_sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def policy():
    return {
        "version": VERSION, "history": "all four own slots of the sealed iterative-v2 experiment; no other method",
        "scope": "terminal stop and measured rejected branch are separate; sampled collision is not whole-layout infeasibility",
        "endpoints": "check visits, including repeated checks; accepted means endpoint collision check pass, not path/release success",
        "first_collision": "record earliest measured evaluation sample AND first measured incomplete-task sample separately; passive state below belongs to incomplete-task query",
        "missing": "null plus absent_fields; never infer a missing measurement or passive pose",
        "passive": "world base XY/yaw and joint readback at first measured stop-task query; tool/holding from same task boundary, explicitly scoped",
        "overlap": "per footprint component intersection area and projected extents; component areas are not summed",
        "best": "minimum J among complete verified cycles only; null if none",
        "maximum_feedback_bytes": MAX_FEEDBACK_BYTES, "overflow": "fail closed, no silent truncation",
    }


def load_history(audit_path, workspace):
    """Bind the verified offline audit to all original inputs and eight summaries."""
    root = Path(workspace).resolve()
    audit_path = Path(audit_path).resolve()
    if not audit_path.is_relative_to(root):
        raise ValueError("history_outside_workspace")
    audit = json.loads(audit_path.read_bytes())
    if audit["schema"] != "case2_iterative_v2_completed_offline_audit_v1":
        raise ValueError("history_audit_schema")
    inputs = dict(audit["source_sha256"])
    for name, digest in inputs.items():
        path = (root / name).resolve()
        if not path.is_relative_to(root) or file_sha(path) != digest:
            raise ValueError("history_input_integrity:" + name)
    rows = audit["rows"]
    if len(rows) != 8 or len({r["slot_id"] for r in rows}) != 8:
        raise ValueError("history_eight_slots")
    histories = {}
    for method in ("base", "rcp"):
        arm = root / ("results/case2/vlm/iter2_" + method)
        result = json.loads((arm / "results.json").read_bytes())
        if fingerprint(result["payload"]) != result["sha256"]:
            raise ValueError("history_results_integrity")
        own = [r for r in rows if r["method"] == method]
        if len(own) != 4:
            raise ValueError("history_method_count")
        summaries = []
        for row, original in zip(own, result["payload"]["rows"]):
            for key in ("candidate_sha256", "category", "first_witness", "generation", "index", "complete", "M", "A", "J"):
                if row[key] != original[key]:
                    raise ValueError("history_row_mismatch:" + key)
            directory = arm / f"generation_{row['generation']:03d}" / f"proposal_{row['index']:03d}"
            summary = directory / "summary.json"
            if json.loads(summary.read_bytes()) != original:
                raise ValueError("history_summary_mismatch")
            candidate = json.loads((directory / "candidate_decoded.json").read_bytes())
            if fingerprint(candidate) != row["candidate_sha256"] or candidate["layout"] != row["layout"]:
                raise ValueError("history_candidate_mismatch")
            for name, digest in original["sealed_artifact_sha256"].items():
                path = (directory / name).resolve()
                if not path.is_relative_to(directory) or file_sha(path) != digest:
                    raise ValueError("history_slot_seal")
            for path in (summary, arm / "results.json", arm / "manifest.json"):
                inputs[path.relative_to(root).as_posix()] = file_sha(path)
            summaries.append({"slot_id": row["slot_id"], "candidate_sha256": row["candidate_sha256"],
                              "summary": summary.relative_to(root).as_posix(), "summary_sha256": file_sha(summary)})
        histories[method] = {"root": arm.relative_to(root).as_posix(), "manifest_sha256": file_sha(arm / "manifest.json"),
                             "results_sha256": file_sha(arm / "results.json"), "slots": summaries}
    provenance = {"schema": "case2_feedback_history_provenance_v1", "audit": audit_path.relative_to(root).as_posix(),
                  "audit_sha256": file_sha(audit_path), "original_inputs_sha256": inputs, "methods": histories}
    return copy.deepcopy(rows), provenance


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def measured_collision(witness, scope):
    if not witness:
        return None
    for contact in witness.get("contacts", []):
        pair = contact.get("links", contact.get("pair"))
        distance = contact.get("minimum_distance_m", contact.get("distance_m"))
        penetration = contact.get("penetration_m", contact.get("max_penetration_m"))
        depth = -distance if finite_number(distance) and distance < 0 else penetration
        if pair and finite_number(depth) and depth > 0:
            return {"scope": scope, "task": (witness.get("operation") or {}).get("task"),
                    "waypoint": (witness.get("operation") or {}).get("stage"), "pair": pair, "depth_m": depth,
                    "signed_distance_m": distance, "evidence_object_sha256": witness.get("object_sha256"),
                    "query_index_in_block": witness.get("query_index_in_block")}
    return None


def outcome(row):
    missing = []
    stop = row.get("first_witness") or {}
    result = {"source_slot": row["slot_id"], "candidate_sha256": row["candidate_sha256"], "category": row["category"],
              "evaluation_status": row.get("evaluation_status"), "M": row.get("M"), "A": row.get("A"), "J": row.get("J"),
              "selector": {"layout": copy.deepcopy(row["layout"]), "order_id": row["order_id"]},
              "first_stop": {"task": stop.get("task"), "waypoint": stop.get("phase", stop.get("last_attempted_phase")),
                             "reason": stop.get("reason"), "failure_reasons": copy.deepcopy(row.get("failure_reasons", []))},
              "endpoint_checks": None, "all_checked_endpoints_collide_at": [], "first_measured_branch_collision": None, "passive_robot": None,
              "footprint_overlaps": None,
              "first_global_measured_collision": measured_collision(row.get("first_global_measured_witness"), "first_rejected_sample_of_entire_evaluation_not_whole_layout")}
    stages = row.get("endpoint_stages")
    if stages:
        result["endpoint_checks"] = []
        for stage in STAGES:
            data = stages.get(stage)
            if data is None:
                missing.append("endpoint_checks." + stage)
                continue
            if "endpoint_statuses" not in data:
                result["endpoint_checks"].append({"waypoint": stage, "checked": None, "accepted": None})
                missing.append("endpoint_checks." + stage + ":statuses_not_recorded")
                continue
            states = data["endpoint_statuses"]
            checked = sum(v for k, v in states.items() if k != "not_recorded")
            if checked and states.get("collision", 0) == checked:
                result["all_checked_endpoints_collide_at"].append(stage)
            result["endpoint_checks"].append({"waypoint": stage, "options_per_node": data.get("options_per_node"),
                "checked": sum(v for k, v in states.items() if k != "not_recorded"), "accepted": states.get("pass", 0),
                "collision": states.get("collision", 0), "unresolved": states.get("unresolved", 0),
                "visits_without_recorded_check": states.get("not_recorded", 0)})
    else:
        missing.append("endpoint_checks:not_recorded_or_physics_not_run")
    witness = row.get("first_stop_task_measured_witness")
    if witness:
        result["first_measured_branch_collision"] = measured_collision(witness, "rejected_sample_of_stop_task_not_whole_layout")
        active = witness.get("robot")
        passive = {"Fanuc": "UR5e", "UR5e": "Fanuc"}.get(active)
        boundary = ((row.get("stop_task_incoming_state") or {}).get("robots") or {}).get(passive)
        joints = (witness.get("robot_readbacks") or {}).get(passive)
        if passive and joints is not None:
            result["passive_robot"] = {"robot": passive, "base_world_xy_yaw": copy.deepcopy(row["layout"].get(passive + "_base")),
                "joints_rad_at_measured_query": copy.deepcopy(joints), "TCP_world_at_measured_query": None,
                "boundary_state": {k: copy.deepcopy(boundary.get(k)) for k in ("stage", "holding", "tool_closed")} if boundary else None,
                "boundary_state_scope": "incoming boundary of same incomplete task; not a new tool measurement at query"}
            missing.append("passive_robot.TCP_world_at_measured_query:not_recorded_no_FK_inference")
            if boundary is None:
                missing.append("passive_robot.boundary_state")
    if result["first_global_measured_collision"] is None:
        missing.append("first_global_measured_collision:no_measured_pair_recorded")
    if result["first_measured_branch_collision"] is None:
        missing.append("first_measured_branch_collision:no_measured_pair_recorded")
    if result["passive_robot"] is None:
        missing.append("passive_robot:no_query_readback_recorded")
    overlaps = row.get("overlaps")
    if overlaps:
        result["footprint_overlaps"] = [{"pair": o["resources"], "components": o["components"],
            "intersection_area_m2": o["intersection_area_m2"], "intersection_bbox_extent_m": o.get("intersection_bbox_extent_m"),
            "SAT_axis_overlaps_m": o.get("SAT_axis_overlaps_m"), "area_scope": "one_component_pair_not_additive_across_same_resource"} for o in overlaps]
    elif row["category"] == "out_of_domain":
        missing.append("footprint_overlaps:no_numeric_overlap_recorded")
    if result["first_stop"]["task"] is None:
        missing.append("first_stop.task:domain_gate_or_not_recorded")
    if result["first_stop"]["waypoint"] is None:
        missing.append("first_stop.waypoint:domain_gate_or_not_recorded")
    result["absent_fields"] = missing
    return result


def feedback(rows, method, provenance_sha256):
    if method not in ("base", "rcp") or any(r.get("method") != method for r in rows):
        raise ValueError("feedback_cross_method_history")
    items = [outcome(row) for row in rows]
    eligible = [row for row in rows if previous.legacy.eligible(row)]
    best = min(eligible, key=lambda r: (r["J"], r["generation"], r["index"])) if eligible else None
    value = {"schema": VERSION, "source": "own_four_sealed_iterative_v2_results_only", "provenance_sha256": provenance_sha256,
             "best": next((i for i in items if best and i["source_slot"] == best["slot_id"]), None),
             "category_counts": dict(Counter(r["category"] for r in rows)), "outcomes": items,
             "interpretation": {"search_inconclusive": "Feasibility remains undetermined; guard/IK/work limit is not physical impossibility.",
                 "branch_collision": "Positive measured penetration at a rejected sample only; no universal layout rejection follows.",
                 "out_of_domain": "Declared XY footprint/domain violation, not a CAD motion collision.",
                 "endpoint_accepted": "Collision endpoint check pass only; path, transported geometry and release may still fail.",
                 "absent": "null/absent_fields is missing evidence, never zero penetration or HOME by assumption."}}
    if len(json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()) > MAX_FEEDBACK_BYTES:
        raise ValueError("compact_feedback_size_exceeded_no_truncation")
    return value


class Protocol:
    __file__ = __file__
    selector = previous.legacy.selector
    schema = staticmethod(previous.legacy.schema)
    category = staticmethod(previous.legacy.category)
    eligible = staticmethod(previous.legacy.eligible)
    ranked = staticmethod(previous.legacy.ranked)
    feedback = staticmethod(previous.feedback)  # Current batch summary only; no further generation in this experiment.
    MARKER = previous.legacy.MARKER

    def __init__(self, method, frozen_feedback):
        if method not in ("base", "rcp") or frozen_feedback.get("schema") != VERSION:
            raise ValueError("continuation_protocol")
        self.method = method
        self.frozen_feedback = copy.deepcopy(frozen_feedback)
        self.VERSION = PROMPT_VERSION + "_" + method
        self.PROMPT_VERSION = self.VERSION

    def prompt(self, image_manifest, count, generation, prior=None):
        if prior is not None and prior != self.frozen_feedback:
            raise ValueError("continuation_feedback_changed")
        original = previous.legacy.prompt(image_manifest, count, 2, self.frozen_feedback)
        prefix, tail = original.split(self.MARKER, 1)
        text, context = prefix.split("\n", 1)
        context = json.loads(context)
        context["prompt_version"] = PROMPT_VERSION
        refinement = json.loads(tail)
        refinement["rules"] = ["Use only the four sealed own-history outcomes provided here; never use the other method's history.",
            "best is null unless a verified complete cycle exists. No invented feasible parent or numerical result.",
            "Distinguish terminal stop waypoint from earlier measured rejected branches. Endpoint pass is not path/release success.",
            "Use measured passive-robot state and overlaps when proposing. Missing data is absent, not an inferred HOME state.",
            "Every response entry consumes a slot, including duplicate/invalid selectors. No repair, replacement or trajectory reuse."]
        common = text + "\n" + json.dumps(context, sort_keys=True, separators=(",", ":"))
        common += "\n\nCOMPACT_FEEDBACK_PROTOCOL_V3_JSON\n" + json.dumps(policy(), sort_keys=True, separators=(",", ":"))
        if self.method == "rcp":
            common += previous.rcp.START + json.dumps(previous.rcp.block(), sort_keys=True, separators=(",", ":")) + previous.rcp.END
        return common + self.MARKER + json.dumps(refinement, sort_keys=True, separators=(",", ":"))
