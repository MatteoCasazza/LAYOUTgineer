"""Opt-in v2 lateral vacuum candidate sweeps. No arm/IK/allocation changes."""
from contextlib import contextmanager
import copy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pybullet as p

from thesis.benchmarks.case2_task_frames import ROOT, materialize_task_frames
from thesis.benchmarks.case2_static_scene import build_case2_static_scene, object_bounds_components, box_bounds, translation, bounds_overlap
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
from thesis.benchmarks.case2_fanuc_proxy_pybullet import temporary_derivative, stem_length, digest
from thesis.benchmarks.industrial_kitting_pybullet import transform_to_pose, load_physical_object
from thesis.visualization.industrial_kitting_scene_renderer import _mesh_vertices
from thesis.benchmarks.case2_vacuum_diameter_audit import disk_clearances

SPEC_PATH = ROOT / "assets/case2/task_frames/fanuc_lateral_candidates_v2.json"
PASS = "geometric cross-tool candidate PASS"
FAIL = "geometric cross-tool candidate FAIL"
SEGMENTS = ("source_PRE_GRASP", "source_GRASP_OUT", "assembly_PRE_PLACE", "assembly_PLACE_OUT")


def lateral_face_inventory(record, parameters, radius_m):
    """Enumerate all four outer lateral planes; verify full rectangles in STL.

    The CAD report/hash checks remain in the scene loader. Two triangles must
    share a diagonal and cover all four rectangle corners, with no hole.
    """
    path = ROOT / "assets/case2/electronic_control_box/v2_1_1" / record["files"]["stl"]
    triangles = _mesh_vertices(path.read_bytes()).reshape(-1, 3, 3)
    inventory = []
    for axis, label, half, width in ((0, "X", parameters["terminal_length"]/2, parameters["terminal_width"]),
                                     (1, "Y", parameters["terminal_width"]/2, parameters["terminal_length"])):
        tangent = 1-axis
        for sign in (-1, 1):
            plane = triangles[np.all(triangles[:, :, axis] == sign*half, axis=1)]
            corners = {(u, z) for u in (-width/2, width/2) for z in (0, parameters["terminal_height"])}
            projected = [frozenset((float(v[tangent]), float(v[2])) for v in tri) for tri in plane]
            valid = len(projected) == 2 and all(len(t) == 3 for t in projected) and set.union(*(set(t) for t in projected)) == corners
            if valid:
                shared = projected[0] & projected[1]
                valid = len(shared) == 2 and len({v[0] for v in shared}) == 2 and len({v[1] for v in shared}) == 2
            if not valid:
                raise ValueError(f"Lateral face {label}{sign} is not a proven full rectangle")
            clearance = disk_clearances([0, parameters["terminal_height"]/2], [-width/2, width/2, 0, parameters["terminal_height"]], radius_m*1000)
            inventory.append({"face": label+("+" if sign > 0 else "-"), "axis": axis, "sign": sign,
                              "plane_coordinate_mm": sign*half, "clearances": clearance, "full_rectangle_stl_triangle_count": len(plane)})
    return inventory


def resolve_candidates(scene, spec):
    frames = materialize_task_frames(scene)
    manifest = json.loads((ROOT / frames["manifest_path"]).read_text())
    records = {r["id"]: r for r in manifest["parts"]}
    nominal = {t["part"]: t for t in frames["tasks"]}
    parameters = manifest["parameters"]
    tool = json.loads((ROOT/spec["tool_config"]).read_text())
    candidates = []
    for entry in spec["candidates"]:
        pid = entry["part"]
        if pid not in ("P3", "P6"):
            raise ValueError("Expected P3/P6 lateral candidates")
        ancestors = set()
        def visit(part):
            for parent in records[part]["predecessors"]:
                if parent not in ancestors:
                    ancestors.add(parent); visit(parent)
        visit(pid)
        if set(entry["installed_predecessors"]) != ancestors - {"P0"}:
            raise ValueError("Installed predecessors differ from manifest ancestry")
        faces = lateral_face_inventory(records[pid], parameters, tool["cup_diameter_m"]/2)
        for face in faces:
            if not face["clearances"]["geometrically_compatible"]:
                continue
            axis, sign = face["axis"], face["sign"]
            g = np.eye(4)
            g[:3, :3] = [[0, 0, -sign], [0, 1, 0], [sign, 0, 0]] if axis == 0 else [[0, -sign, 0], [0, 0, -sign], [1, 0, 0]]
            g[:3, 3] = [0, 0, parameters["terminal_height"]*.0005]
            g[axis, 3] = face["plane_coordinate_mm"]*.001
            conditions = list(spec["source_conditions"][pid])
            conditions += spec.get("additional_source_conditions_by_face", {}).get(pid, {}).get(face["face"], [])
            for condition in conditions:
                task = nominal[pid]
                source, goal = np.array(task["source_part_world_transform"]), np.array(task["goal_part_world_transform"])
                if condition == "raised_diagnostic_support":
                    source[2, 3] += spec["raised_diagnostic_support"]["source_raise_m"]
                elif condition != "current_plane":
                    raise ValueError("Unknown diagnostic source condition")
                source_tcp, place_tcp = source @ g, goal @ g
                normal = np.eye(3)[:, axis]*sign
                source_normal, goal_normal = source[:3, :3] @ normal, goal[:3, :3] @ normal
                up = np.array(scene["frames"]["assembly"])[:3, 2]
                def moved(t, offset):
                    out = t.copy(); out[:3, 3] += offset; return out
                waypoints = {"source_PRE": moved(source_tcp, spec["source_pre_distance_m"]*source_normal),
                             "source_GRASP": source_tcp, "source_OUT": moved(source_tcp, spec["source_out_height_m"]*up),
                             "assembly_PRE": moved(place_tcp, spec["assembly_pre_height_m"]*up),
                             "assembly_PLACE": place_tcp, "assembly_OUT": moved(place_tcp, spec["assembly_out_distance_m"]*goal_normal)}
                candidates.append({"variant_id": f"{pid}_{face['face']}_{condition}", "part": pid,
                                   "face": face["face"], "face_inventory": faces, "face_geometry": face,
                                   "source_condition": condition, "side_sign": sign, "side_axis": axis,
                                   "previous_seed_variant": axis == 0 and sign == entry["side_sign"] and condition == "current_plane",
                                   "installed_predecessors": list(entry["installed_predecessors"]), "grasp_part_tcp": g.tolist(),
                                   "source_part_world": source.tolist(), "goal_part_world": goal.tolist(),
                                   "waypoints": {k:t.tolist() for k,t in waypoints.items()}, "assembly_insertion_axis_world": (-up).tolist()})
    return candidates, manifest, frames


def sampled_segment(start, end, max_step):
    if not math.isfinite(max_step) or max_step <= 0:
        raise ValueError("Expected finite positive sampling step")
    a, b = np.array(start), np.array(end)
    if not np.array_equal(a[:3, :3], b[:3, :3]):
        raise ValueError("Candidate sweep supports fixed orientation only")
    intervals = max(1, math.ceil(float(np.linalg.norm(b[:3, 3]-a[:3, 3]))/max_step))
    while True:
        poses = []
        for index in range(intervals+1):
            t = a.copy()
            t[:3, 3] = a[:3, 3] + (index/intervals)*(b[:3, 3]-a[:3, 3])
            if index == intervals:
                t = b.copy()
            poses.append(t)
        # Refine instead of accepting a floating-point overshoot via epsilon.
        if all(float(np.linalg.norm(right[:3, 3]-left[:3, 3])) <= max_step for left, right in zip(poses, poses[1:])):
            break
        intervals += 1
    yield from enumerate(poses)


def assembly_samples(candidate, spec, cad_part_report):
    """Replay existing CAD sample offsets exactly; prefix only above its start.

    Do not extend sampled CAD evidence to untested intermediate offsets.
    """
    start = np.array(candidate["waypoints"]["assembly_PRE"])
    goal = np.array(candidate["waypoints"]["assembly_PLACE"])
    lift = cad_part_report["lift_mm"]
    intervals = cad_part_report["sample_count"]-1
    join = goal.copy(); join[2, 3] += lift*.001
    if start[2, 3] < join[2, 3]:
        raise ValueError("Candidate pre-place must be above the CAD sweep start")
    prefix = [(t, None) for _, t in sampled_segment(start, join, spec["max_sample_step_m"])][:-1]
    replay = []
    for index in range(intervals+1):
        offset_mm = lift*(intervals-index)/intervals
        tcp = goal.copy(); tcp[2, 3] += offset_mm*.001
        replay.append((tcp, offset_mm))
    return [(i, tcp, offset) for i, (tcp, offset) in enumerate(prefix+replay)]


@contextmanager
def candidate_tool_urdf(source_urdf, source_zip, tool_config_path):
    """Reuse full derivative builder, extract its unchanged fixed tool subtree."""
    with temporary_derivative(source_urdf, source_zip, tool_config_path=tool_config_path) as (path, metadata):
        full = ET.parse(path).getroot()
        names = {"vacuum_tool", "vacuum_lip", "vacuum_tcp", "vacuum_contact"}
        root = ET.Element("robot", name="fanuc_vacuum_v2_tool_subassembly")
        for link in full.findall("link"):
            if link.get("name") in names:
                root.append(copy.deepcopy(link))
        for joint in full.findall("joint"):
            if joint.find("parent").get("link") in names and joint.find("child").get("link") in names:
                root.append(copy.deepcopy(joint))
        tool_path = path.parent / "candidate_tool_only.urdf"
        ET.ElementTree(root).write(tool_path, encoding="utf-8", xml_declaration=True)
        yield tool_path, metadata


def set_pose(body, transform):
    position, orientation = transform_to_pose(transform)
    p.resetBasePositionAndOrientation(body, position, orientation)
    p.resetBaseVelocity(body, [0, 0, 0], [0, 0, 0])


def nonpositive_points(a, b, distance, link_a=-1):
    return [point for point in p.getClosestPoints(a, b, distance, linkIndexA=link_a) if point[8] <= 0.]


def aabbs_separated(a, b):
    aa, bb = p.getAABB(a), p.getAABB(b)
    return bool(np.any(np.minimum(aa[1], bb[1]) < np.maximum(aa[0], bb[0])))


def inspect_candidate(candidate, scene, tool_path, tool_config, spec, cad_sweep):
    pid = candidate["part"]
    with direct_connection() as client:
        loaded = load_case2_static_scene(scene)
        ids = loaded["object_ids"]
        for parent in candidate["installed_predecessors"]:
            set_pose(ids[parent], scene["goal_transforms"][parent])
        tool = p.loadURDF(str(tool_path), useFixedBase=True)
        tool_links = {"vacuum_tool": -1}
        for i in range(p.getNumJoints(tool)):
            tool_links[p.getJointInfo(tool, i)[12].decode()] = i
        physical = {name: i for name, i in tool_links.items() if p.getCollisionShapeData(tool, i)}
        part = ids[pid]
        support = None
        support_description = None
        if candidate["source_condition"] == "raised_diagnostic_support":
            xy = spec["raised_diagnostic_support"]["footprint_dimensions_m"]
            source_t = np.array(candidate["source_part_world"])
            table = next(o for o in scene["physical_objects"] if o["name"] == "table")
            table_top = np.array(table["world_transform"])[2, 3]+table["geometry"]["dimensions"][2]/2
            height = source_t[2, 3]-table_top
            support_t = source_t.copy(); support_t[2, 3] = table_top+height/2
            # Below-main-body features (the key) must lie outside pedestal XY.
            obj = next(o for o in scene["physical_objects"] if o["name"] == pid)
            vertices = _mesh_vertices((ROOT/obj["geometry"]["visual_mesh"]).read_bytes()).reshape(-1,3)*.001
            lower = vertices[vertices[:,2] < 0]
            if len(lower) and not any(lower[:,axis].min() > xy[axis]/2 or lower[:,axis].max() < -xy[axis]/2 for axis in (0,1)):
                raise ValueError("Diagnostic pedestal overlaps underside key")
            support_description = {"name":"diagnostic_source_support", "role":"diagnostic_only", "geometry":{"kind":"box", "dimensions":[*xy,height]},
                                   "world_transform":support_t.tolist(), "height_above_table_m":height,
                                   "source_raise_m":spec["raised_diagnostic_support"]["source_raise_m"], "support_top_world_z_m":source_t[2,3], "underside_key_xy_separated":True}
            support = load_physical_object(support_description)
            ids = {**ids, "diagnostic_source_support":support}
        environment = {name: body for name, body in ids.items() if name != pid}
        tool_tcp = np.eye(4); tool_tcp[2, 3] = tool_config["flange_to_contact_m"]
        tool_tcp_inv = np.linalg.inv(tool_tcp)
        source, goal = np.array(candidate["source_part_world"]), np.array(candidate["goal_part_world"])
        predecessor_pairs = {"P0", *candidate["installed_predecessors"]}
        model_objects = {o["name"]: o for o in scene["physical_objects"]}
        if support_description is not None:
            model_objects["diagnostic_source_support"] = support_description
        actual_env_bounds = {name: object_bounds_components(model_objects[name], scene["goal_transforms"][name] if name in candidate["installed_predecessors"] else model_objects[name]["world_transform"]) for name in environment}
        part_local = np.array(model_objects[pid]["local_mesh_bounds_m"])
        sweep = next(x for x in cad_sweep["parts"] if x["part_id"] == pid)
        if sweep["status"] != "PASS" or not predecessor_pairs <= set(sweep["installed_parts"]):
            raise ValueError("CAD sweep does not cover candidate predecessor subset")
        aggregate, segments = {}, []
        for segment in SEGMENTS:
            start_name, end_name = {"source_PRE_GRASP": ("source_PRE", "source_GRASP"),
                                    "source_GRASP_OUT": ("source_GRASP", "source_OUT"),
                                    "assembly_PRE_PLACE": ("assembly_PRE", "assembly_PLACE"),
                                    "assembly_PLACE_OUT": ("assembly_PLACE", "assembly_OUT")}[segment]
            samples = assembly_samples(candidate, spec, sweep) if segment == "assembly_PRE_PLACE" else [(i, t, 0. if segment == "assembly_PLACE_OUT" else None) for i, t in sampled_segment(candidate["waypoints"][start_name], candidate["waypoints"][end_name], spec["max_sample_step_m"])]
            events, first, missing_contact, unresolved, sample_trace = 0, None, 0, 0, []
            minimum_lip_distance = None
            support_contacts = 0
            support_min_distance = None
            support_queries = []
            for index, tcp, cad_offset_mm in samples:
                if segment == "source_PRE_GRASP":
                    part_t = source
                elif segment == "assembly_PLACE_OUT":
                    part_t = goal
                else:
                    part_t = (source if segment == "source_GRASP_OUT" else goal).copy()
                    anchor = np.array(candidate["waypoints"]["source_GRASP" if segment == "source_GRASP_OUT" else "assembly_PLACE"])
                    part_t[:3, 3] += tcp[:3, 3]-anchor[:3, 3]
                    if cad_offset_mm is not None:
                        part_t = goal.copy(); part_t[2, 3] += cad_offset_mm*.001
                set_pose(part, part_t)
                set_pose(tool, tcp @ tool_tcp_inv)
                p.performCollisionDetection()
                violations = []
                # Only cup lip / own part is intentional; mount/stem contacts fail.
                lip_contact = False
                lip_distance = None
                for name, link in physical.items():
                    points = nonpositive_points(tool, part, spec["query_distance_m"], link)
                    if name == "vacuum_lip":
                        lip_contact = bool(points)
                        lip_distance = min((x[8] for x in points), default=None)
                        if lip_distance is not None:
                            minimum_lip_distance = lip_distance if minimum_lip_distance is None else min(minimum_lip_distance, lip_distance)
                    elif points:
                        violations.append((name, pid, min(x[8] for x in points), "unexpected_tool_part"))
                    for env_name, body in environment.items():
                        hits = nonpositive_points(tool, body, spec["query_distance_m"], link)
                        if hits:
                            violations.append((name, env_name, min(x[8] for x in hits), "unexpected_tool_environment"))
                contact_required = segment in ("source_GRASP_OUT", "assembly_PRE_PLACE") or (segment == "source_PRE_GRASP" and index == samples[-1][0])
                if contact_required and not lip_contact:
                    missing_contact += 1
                for env_name, body in environment.items():
                    if env_name == "diagnostic_source_support" and segment.startswith("source"):
                        points = p.getClosestPoints(part, body, spec["query_distance_m"])
                        gap = float(part_t[2,3]-source[2,3])
                        minimum = min((x[8] for x in points), default=None)
                        support_queries.append({"sample":index, "minimum_distance_m":minimum,
                                                "body_bottom_to_support_plane_gap_m":gap,
                                                "nominal_support_contact":gap == 0.,
                                                "classification":"intentional_source_support" if gap == 0. else "separating_from_source_support"})
                        if minimum is not None:
                            support_min_distance = minimum if support_min_distance is None else min(support_min_distance,minimum)
                        support_contacts += sum(x[8] <= 0. for x in points)
                        if gap < 0.:
                            violations.append((pid,env_name,minimum,"unexpected_part_environment"))
                        continue
                    if aabbs_separated(part, body):
                        continue
                    # Existing source-of-truth STEP sweep covers unchanged vertical
                    # part path against this predecessor subset; Bullet concave /
                    # concave queries alone are not a collision certificate.
                    actual_part_bound = box_bounds(part_local[1]-part_local[0], part_t @ translation((part_local[0]+part_local[1])/2))
                    if all(np.any(bounds_overlap(actual_part_bound, bound) < 0) for bound in actual_env_bounds[env_name]):
                        continue
                    cad_covered = segment.startswith("assembly") and env_name in predecessor_pairs and cad_offset_mm is not None
                    if cad_covered:
                        continue
                    obj = model_objects[env_name]
                    if obj["geometry"]["kind"] == "mesh":
                        unresolved += 1
                        continue
                    hits = nonpositive_points(part, body, spec["query_distance_m"])
                    if hits:
                        violations.append((pid, env_name, min(x[8] for x in hits), "unexpected_part_environment"))
                for a, b, distance, kind in violations:
                    event = {"segment": segment, "sample": index, "pair": [a, b], "distance_m": distance, "kind": kind,
                             "tcp_world_position_m": tcp[:3, 3].tolist()}
                    key = (a, b, kind)
                    if key not in aggregate:
                        aggregate[key] = {"pair": [a, b], "kind": kind, "first_event": event, "minimum_distance_m": distance, "sample_hits": 0}
                    aggregate[key]["minimum_distance_m"] = min(aggregate[key]["minimum_distance_m"], distance)
                    aggregate[key]["sample_hits"] += 1
                    if first is None:
                        first = event
                events += len(violations)
                sample_trace.append({"sample": index, "tcp_world_position_m": tcp[:3, 3].tolist(), "part_world_position_m": part_t[:3, 3].tolist(), "replayed_cad_offset_mm": cad_offset_mm,
                                     "lip_contact": lip_contact, "lip_contact_distance_m": lip_distance, "unexpected_pairs": len(violations)})
            segments.append({"name": segment, "sample_count": len(samples), "max_requested_step_m": spec["max_sample_step_m"],
                             "actual_max_step_m": max(float(np.linalg.norm(b[1][:3, 3]-a[1][:3, 3])) for a, b in zip(samples, samples[1:])),
                             "source_support_queries":support_queries,
                             "intentional_source_support_contact_points": support_contacts,
                             "minimum_intentional_source_support_distance_m":support_min_distance,
                             "minimum_intentional_lip_distance_m": minimum_lip_distance,
                             "unexpected_pair_events": events, "first_obstacle": first, "missing_required_lip_contacts": missing_contact,
                             "unresolved_concave_pair_samples": unresolved, "samples": sample_trace})
        def stage_status(prefix):
            rows = [x for x in segments if x["name"].startswith(prefix)]
            return PASS if all(x["unexpected_pair_events"] == 0 and x["missing_required_lip_contacts"] == 0 and x["unresolved_concave_pair_samples"] == 0 for x in rows) else FAIL
        source_status, assembly_status = stage_status("source"), stage_status("assembly")
        result = {"variant_id":candidate["variant_id"], "part":pid, "face":candidate["face"], "source_condition":candidate["source_condition"],
                  "previous_seed_variant":candidate["previous_seed_variant"], "source_status":source_status, "assembly_status":assembly_status,
                  "status":PASS if source_status == PASS and assembly_status == PASS else FAIL,
                  "candidate_frames":candidate, "diagnostic_source_support":support_description,
                  "natural_face_disk_clearances_mm":candidate["face_geometry"]["clearances"],
                  "segments":segments, "unexpected_pairs":list(aggregate.values()),
                  "cad_predecessor_part_clearance_authority":"Exact replay of prior STEP sample offsets for unchanged part goals/orientation and predecessor subset; actual geometry bounds elsewhere. No concave query clearance assumption.",
                  "tool_shapes":physical, "body_count":p.getNumBodies()}

    result["client_disconnected"] = not bool(p.isConnected(client))
    return result


def run_candidate_check(source_urdf, source_zip):
    spec = json.loads(SPEC_PATH.read_text())
    tool_path = ROOT / spec["tool_config"]
    tool_config = json.loads(tool_path.read_text()); stem_length(tool_config)
    if tool_config["site_mount_xyz_m"] != [0, 0, 0] or tool_config["site_mount_rpy_rad"] != [0, 0, 0]:
        raise ValueError("Candidate root assumes the v1 identity tool-site mounting")
    scene = build_case2_static_scene()
    candidates, manifest, frames = resolve_candidates(scene, spec)
    sweep_path = ROOT / "assets/case2/electronic_control_box/v2_1_1/vertical_assembly_sweep_report.json"
    sweep = json.loads(sweep_path.read_text())
    manifest_path = ROOT / frames["manifest_path"]
    if sweep["status"] != "PASS" or sweep["input_sha256"]["design_manifest.json"] != digest(manifest_path):
        raise ValueError("Stale or failed CAD part sweep")
    for relative, expected in sweep["input_sha256"].items():
        path = manifest_path.parent / relative.replace(chr(92), "/")
        if digest(path) != expected:
            raise ValueError(f"Stale CAD sweep input: {relative}")
    with candidate_tool_urdf(source_urdf, source_zip, tool_path) as (urdf, metadata):
        directory = urdf.parent
        results = [inspect_candidate(c, scene, urdf, tool_config, spec, sweep) for c in candidates]
    return {"schema": "case2_cross_tool_geometric_candidate_v2", "status": PASS if all(x["status"] == PASS for x in results) else FAIL,
            "activation": "candidate_only_not_benchmark", "tool_version": tool_config["tool_version"], "cup_diameter_m": tool_config["cup_diameter_m"],
            "arm_proxy_reference": tool_config["arm_proxy_reference"], "task_results": results,
            "variant_table":[{"variant_id":r["variant_id"], "part":r["part"], "face":r["face"], "source_condition":r["source_condition"],
                              "source_status":r["source_status"], "assembly_status":r["assembly_status"],
                              "first_collision":next((s["first_obstacle"] for s in r["segments"] if s["first_obstacle"] is not None),None),
                              "first_source_collision":next((s["first_obstacle"] for s in r["segments"] if s["name"].startswith("source") and s["first_obstacle"] is not None),None),
                              "first_assembly_collision":next((s["first_obstacle"] for s in r["segments"] if s["name"].startswith("assembly") and s["first_obstacle"] is not None),None),
                              "overall_status":r["status"], "previous_seed_variant":r["previous_seed_variant"]} for r in results],
            "eligibility_status_by_part":{"P3":"unvalidated", "P6":"unvalidated"},
            "eligibility_conclusion":"unvalidated, never ineligible: tested face-center variants only, not every contact location, tool or fixture",
            "enumeration_scope":spec["lateral_face_enumeration"],
            "limits": [spec["scope"], "No Fanuc arm loaded or checked: only unchanged tool subtree extracted from the selected full derivative.",
                       "Source approach lateral, source out vertical with part, assembly insert vertical -Z with part, assembly out lateral after release.",
                       "No epsilon or rounding of Bullet distances. Native margins unchanged. Lip-own-part and explicit part-pedestal support contacts intentional; no tool-environment exceptions.",
                       "CAD predecessor sweep evidence applies to the part only; runtime sampling is not a continuous-path certificate.",
                       "No IK, arm reachability, holding force, payload, dynamics, motion planning or complete feasibility; cross-tool eligibility/allocation unchanged."],
            "proxy_build": metadata, "input_sha256": {str(p.relative_to(ROOT)).replace(chr(92), "/"): digest(p) for p in (SPEC_PATH, tool_path, manifest_path, sweep_path)},
            "nominal_frames_input_sha256": frames["input_content_sha256"],
            "cleanup": {"temporary_directory_removed": not directory.exists(), "clients_disconnected": not bool(p.isConnected(0)), "original_inputs_unchanged": True}}
