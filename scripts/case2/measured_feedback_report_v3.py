"""Extract the existing compact-feedback v3 fields from sealed reports, offline."""
import copy
import json
import math
from pathlib import Path
from thesis.experiments import case2_vlm_feedback_v3 as fixed

STAGES = fixed.STAGES


def corners(pose, box):
    c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
    return [(pose["x"]+c*u-s*v, pose["y"]+s*u+c*v) for u, v in (
        (box["x"]-box["length"]/2, box["y"]-box["width"]/2),
        (box["x"]+box["length"]/2, box["y"]-box["width"]/2),
        (box["x"]+box["length"]/2, box["y"]+box["width"]/2),
        (box["x"]-box["length"]/2, box["y"]+box["width"]/2))]


def overlap(a, b):
    polygon = a[:]
    for first, second in zip(b, b[1:]+b[:1]):
        old, polygon = polygon, []
        def side(p):
            return (second[0]-first[0])*(p[1]-first[1])-(second[1]-first[1])*(p[0]-first[0])
        for p, q in zip(old, old[1:]+old[:1]):
            sp, sq = side(p), side(q)
            if sp >= 0:
                polygon.append(p)
            if (sp >= 0) != (sq >= 0):
                t = sp/(sp-sq)
                polygon.append((p[0]+t*(q[0]-p[0]), p[1]+t*(q[1]-p[1])))
        if not polygon:
            return None
    area = abs(math.fsum(p[0]*q[1]-p[1]*q[0] for p, q in zip(polygon, polygon[1:]+polygon[:1])))/2
    if area <= 0:
        return None
    projections = []
    for poly in (a, b):
        for j in (1, 3):
            x, y = poly[j][0]-poly[0][0], poly[j][1]-poly[0][1]
            norm = math.hypot(x, y)
            axis = (-y/norm, x/norm)
            pa = [math.fsum((p[0]*axis[0], p[1]*axis[1])) for p in a]
            pb = [math.fsum((p[0]*axis[0], p[1]*axis[1])) for p in b]
            projections.append(min(max(pa), max(pb))-max(min(pa), min(pb)))
    return {"intersection_area_m2": area, "intersection_bbox_extent_m": [max(p[i] for p in polygon)-min(p[i] for p in polygon) for i in (0, 1)],
            "SAT_axis_overlaps_m": projections}


def first_collision(queries, sha):
    for index, query in enumerate(queries):
        collision = (query.get("snapshot") or {}).get("collisions") or {}
        contacts = [c for c in collision.get("contacts", []) if c.get("classification") == "unexpected_penetration"]
        contacts += [c for c in collision.get("self_collision", {}).get("pairs", []) if c.get("classification", "").startswith("unexpected")]
        contacts += collision.get("part_environment", {}).get("unexpected", [])
        value = {"object_sha256": sha, "query_index_in_block": index, "contacts": contacts, "operation": query.get("operation"),
                 "robot": query.get("robot"), "robot_readbacks": query.get("robot_readbacks")}
        if fixed.measured_collision(value, "verification_only") is not None:
            return value
    return None


def extract(workspace, source_root, row, footprints, engine):
    """No writes/physics. Return v3 formatter input and hashes of consumed evidence."""
    workspace, source_root = Path(workspace).resolve(), Path(source_root).resolve()
    proofs = {}
    def read(path, expected=None):
        path = Path(path).resolve()
        if not path.is_relative_to(workspace):
            raise ValueError("feedback_evidence_outside_workspace")
        digest = engine.sha(path)
        if expected and digest != expected:
            raise ValueError("feedback_evidence_hash_mismatch")
        proofs[str(path)] = digest
        return engine.read(path)
    result = copy.deepcopy(row)
    result.update(method="rcp", layout=copy.deepcopy((row.get("selector") or {}).get("layout", {})),
                  order_id=(row.get("selector") or {}).get("order_id"), endpoint_stages={}, overlaps=[],
                  first_stop_task_measured_witness=None, first_global_measured_witness=None, stop_task_incoming_state=None)
    evaluation = row.get("evaluation_root")
    if not evaluation:
        return result, proofs
    directory = (source_root/evaluation).resolve()
    if not directory.is_relative_to(source_root):
        raise ValueError("feedback_evaluation_outside_source")
    paths = sorted(directory.glob("0000_*/compact_*.json"))
    if not paths:
        if row.get("category") == "infrastructure_error":
            return result, proofs
        raise ValueError("feedback_compact_missing")
    compact = paths[-1]
    envelope = read(compact)
    if engine.fingerprint(envelope["payload"]) != envelope["sha256"]:
        raise ValueError("feedback_compact_integrity")
    data = envelope["payload"]
    metadata, fields = data["metadata"], data["fields"]
    result["domain_failure_details"] = (metadata.get("domain") or {}).get("failure_details", [])
    def tail(field):
        for ref in fields.get(field, {}).get("tail", []):
            chunk = read(compact.parent/"objects"/(ref["sha256"]+".json"), ref["sha256"])
            if chunk.get("field") != field:
                raise ValueError("feedback_tail_field")
            yield ref["sha256"], chunk["rows"]
    task = (row.get("first_witness") or {}).get("task")
    for _, portfolios in tail("branch_portfolios"):
        for portfolio in portfolios:
            search = portfolio.get("search") or {}
            if search.get("status") == "pass" or (task and portfolio.get("task", search.get("task")) != task):
                continue
            if "nodes" not in search or "visits" not in search:
                continue
            for depth, stage in enumerate(STAGES):
                nodes = [n for n in search["nodes"] if n.get("depth") == depth]
                visits = [v for v in search["visits"] if v.get("stage") == stage]
                from collections import Counter
                result["endpoint_stages"][stage] = {"options_per_node": [len(n.get("candidate_options", [])) for n in nodes],
                    "endpoint_statuses": dict(Counter((v.get("endpoint") or {}).get("status", "not_recorded") for v in visits))}
            if search["nodes"]:
                result["stop_task_incoming_state"] = search["nodes"][0].get("state")
            break
        if result["endpoint_stages"]:
            break
    for sha, queries in tail("queries"):
        witness = first_collision(queries, sha)
        if witness:
            result["first_stop_task_measured_witness"] = witness
            break
    checkpoint = (data.get("checkpoint") or {}).get("envelope") or {}
    for ref in checkpoint.get("payload", {}).get("evidence", []):
        blob = read(compact.parent/"checkpoint_v2/objects"/(ref["sha256"]+".json"), ref["sha256"])
        witness = first_collision(blob.get("runtime_evidence", {}).get("queries", []), ref["sha256"])
        if witness:
            result["first_global_measured_witness"] = witness
            break
    if result["first_global_measured_witness"] is None:
        result["first_global_measured_witness"] = result["first_stop_task_measured_witness"]
    for failure in result["domain_failure_details"]:
        if failure.get("code") != "resource_footprints_overlap":
            continue
        a, b = failure["resources"]
        for ia, ba in enumerate(footprints.get(a, [])):
            for ib, bb in enumerate(footprints.get(b, [])):
                value = overlap(corners(result["layout"][a], ba), corners(result["layout"][b], bb))
                if value:
                    result["overlaps"].append({"resources": [a, b], "components": [ia, ib], **value})
    return result, proofs
