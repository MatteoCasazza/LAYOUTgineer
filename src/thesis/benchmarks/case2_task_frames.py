"""Pure Case 2 task frames: manifest goals, source scene and proposed grasps."""
import copy
import json
from pathlib import Path

import numpy as np

from thesis.benchmarks.case2_static_scene import ROOT, CAD_ROOT, build_case2_static_scene
from thesis.benchmarks.industrial_kitting_layout import pose_spec_to_transform
from thesis.experiments.industrial_kitting_visual_input import canonical_json_bytes, sha256_bytes

SPEC_PATH = ROOT / "assets/case2/task_frames/task_frame_spec_v1.json"
SPEC_V2_PATH = SPEC_PATH.with_name("task_frame_spec_v2.json")
TASK_IDS = tuple(f"P{i}" for i in range(1, 8))
WAYPOINTS = ("pre_grasp", "grasp", "retreat_pick", "pre_place", "place", "retreat_place")


def manifest_transform(record):
    pose = record["nominal_pose"]
    if pose["maps"] != "part_local_to_assembly":
        raise ValueError("Unexpected nominal pose mapping")
    x, y, z, w = np.asarray(pose["quaternion_xyzw"], dtype=float)
    if not np.all(np.isfinite([x, y, z, w])) or not np.isclose(x*x+y*y+z*z+w*w, 1, atol=1e-12, rtol=0):
        raise ValueError("Expected finite unit quaternion")
    t = np.eye(4)
    t[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                 [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                 [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    t[:3, 3] = np.asarray(pose["translation_mm"]) * .001
    return t


def tool_state(profile, active):
    if profile["kind"] == "vacuum":
        return {"vacuum": "on" if active else "off"}
    if profile["kind"] != "parallel_jaw":
        raise ValueError("Unknown tool kind")
    from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG
    values = [profile["grasp_per_finger_m"]] * 2 if active else list(UR5E_HANDE_KITTING_CONFIG.gripper_open_positions)
    return {"gripper": "candidate_grasp" if active else "open", "finger_positions_m": values}


ELIGIBILITY_FIELDS = (
    "nominal_assignment", "validated_eligible_robots",
    "cross_tool_eligibility_status", "eligibility_status_by_robot",
)


def validate_task_eligibility(task, tool_profiles):
    """Validate nominal protocol metadata, not physical grasp feasibility.

    Cross-tool eligibility is deliberately unvalidated in this first dataset.
    The legacy robot/tool fields still describe only the nominal frame set.
    """
    nominal = task.get("nominal_assignment")
    robots = {profile["robot"] for profile in tool_profiles.values()}
    if not isinstance(nominal, str) or nominal not in robots:
        raise ValueError("Expected exactly one nominal_assignment robot")
    profile_robot = tool_profiles[task["tool_profile"]]["robot"]
    if nominal != profile_robot:
        raise ValueError("nominal_assignment must match the nominal tool profile")
    eligible = task.get("validated_eligible_robots")
    if not isinstance(eligible, list) or nominal not in eligible:
        raise ValueError("nominal_assignment must belong to validated_eligible_robots")
    if eligible != [nominal]:
        raise ValueError("Initial validated eligibility must contain only nominal_assignment")
    if task.get("cross_tool_eligibility_status") != "unvalidated":
        raise ValueError("Cross-tool eligibility must remain unvalidated")
    expected = {robot: "validated" if robot == nominal else "unvalidated" for robot in robots}
    if task.get("eligibility_status_by_robot") != expected:
        raise ValueError("Unverified robot/task combinations must remain unvalidated")


def resolve_task_frames(scene, manifest, spec):
    """Resolve pure input dictionaries; no backend, pose cache or CAD mutation."""
    if manifest["units"] != "mm" or spec["units"] != "m/rad":
        raise ValueError("Unexpected units")
    entries = spec["tasks"]
    if [e["part"] for e in entries] != list(TASK_IDS):
        raise ValueError("Expected exactly P1-P7, excluding P0")
    records = {r["id"]: r for r in manifest["parts"]}
    if records["P0"]["initial_state"] != "preloaded_fixed":
        raise ValueError("P0 must be preloaded/fixed")
    heights = spec["protocol_heights_m"]
    if set(heights) != {"pre_grasp", "retreat_pick", "pre_place", "retreat_place"} or not all(np.isfinite(x) and x > 0 for x in heights.values()):
        raise ValueError("Expected four finite positive protocol heights")
    assembly = np.asarray(scene["frames"]["assembly"])
    up = assembly[:3, :3] @ [0., 0., 1.]
    tasks = []
    for entry in entries:
        if set(entry) != {"part", "tool_profile", "grasp_rule", *ELIGIBILITY_FIELDS}:
            raise ValueError("Task entries may not override manifest goals or precedences")
        validate_task_eligibility(entry, spec["tool_profiles"])
        pid = entry["part"]
        record = records[pid]
        profile = spec["tool_profiles"][entry["tool_profile"]]
        rule = entry["grasp_rule"]
        if rule["kind"] == "manifest_flat_region_center":
            xmin, xmax, ymin, ymax, z = record["natural_flat_region_local_mm"]
            point = np.array([(xmin+xmax)/2, (ymin+ymax)/2, z]) * .001
        elif rule["kind"] == "candidate_tcp":
            point = rule["position_m"]
        else:
            raise ValueError("Unknown grasp rule")
        grasp = pose_spec_to_transform({"position": list(point), "orientation_rpy": spec["tcp_orientation_in_part_rpy"]})
        station = scene["source_stations"][f"source_{pid}"]
        source = np.asarray(station["world_transform"]) @ station["part_in_source_transform"]
        goal = assembly @ manifest_transform(record)  # Never scene cached goals or JSON CAD coordinates.
        axis = record["insertion_axis"]
        if axis["frame"] != "assembly" or not np.allclose(axis["unit_vector"], [0, 0, -1], atol=0, rtol=0):
            raise ValueError("Expected assembly -Z insertion")
        source_tcp, place_tcp = source @ grasp, goal @ grasp
        predecessors = list(record["predecessors"])
        if any(p not in ("P0", *TASK_IDS[:TASK_IDS.index(pid)]) for p in predecessors):
            raise ValueError("Manifest graph is not in canonical topological order")
        waypoints = {}
        for name in WAYPOINTS:
            transform = (source_tcp if name in ("pre_grasp", "grasp", "retreat_pick") else place_tcp).copy()
            if name in heights:
                transform[:3, 3] += heights[name] * up
            if not np.all(np.isfinite(transform)):
                raise ValueError(f"Non-finite pose: {pid}/{name}")
            active_before = name in ("retreat_pick", "pre_place", "place")
            active_after = name in ("grasp", "retreat_pick", "pre_place")
            waypoints[name] = {
                "frame": "world", "tcp_link": profile["tcp_link"], "world_transform": transform.tolist(),
                "tcp_z_world": transform[:3, 2].tolist(), "approach_axis_world": (-up).tolist(),
                "tool_state_before": tool_state(profile, active_before),
                "tool_state_after": tool_state(profile, active_after),
                "carrying_after": active_after,
                "event": "activate_candidate_grasp" if name == "grasp" else "release" if name == "place" else None,
            }
        tasks.append({"part": pid, "robot": profile["robot"], "tool": profile["tool"],
                      "tcp_link": profile["tcp_link"], "mount_frame": profile["mount_frame"],
                      "status": "proposed_unvalidated", "source_frame": f"source_{pid}",
                      "predecessors": predecessors, "task_predecessors": [x for x in predecessors if x != "P0"],
                      "initial_requirements": [x for x in predecessors if x == "P0"],
                      "insertion_axis_assembly": list(axis["unit_vector"]), "insertion_axis_world": (-up).tolist(),
                      "grasp_transform_part_tcp": grasp.tolist(), "attachment_transform_tcp_part": np.linalg.inv(grasp).tolist(),
                      "source_part_world_transform": source.tolist(), "goal_part_world_transform": goal.tolist(),
                      "protocol_heights_m": copy.deepcopy(heights), "waypoints": waypoints,
                      **{key: copy.deepcopy(entry[key]) for key in ELIGIBILITY_FIELDS}})
    return {"schema": "case2_resolved_task_frames_v1", "units": "m/rad", "pose_convention": "T_parent_child; TCP link frame, not COM",
            "status": "FRAMES_MATERIALIZED_ONLY", "initial_state": {"P0": "preloaded_fixed"},
            "scope": spec["scope"], "protocol_note": spec["protocol_note"],
            "validation_status": {"grasp": "unvalidated; especially P3/P6 Hand-E", "reachability": "not_evaluated", "robot_collision": "not_evaluated", "motion_feasibility": "not_evaluated"},
            "manual_fastening": "After P7, outside robot cycle", "tasks": tasks,
            "input_content_sha256": {"manifest": sha256_bytes(canonical_json_bytes(manifest)), "spec": sha256_bytes(canonical_json_bytes(spec))}}


def materialize_task_frames(scene=None, spec_path=SPEC_PATH):
    """Public API; final part poses and DAG always read from the CAD manifest."""
    spec = json.loads(Path(spec_path).read_text(encoding="utf-8"))
    overlay = spec if spec.get("schema") == "case2_task_frame_spec_v2" else None
    scene_version = "v1"
    if overlay is not None:
        if ((ROOT/overlay["base_spec"]).resolve() != SPEC_PATH.resolve() or overlay["scene_version"] != "v2"
                or overlay["units"] != "m/rad" or overlay["changed_nominal_waypoints"] != {"P6":["pre_grasp","grasp","retreat_pick"]}):
            raise ValueError("Expected v2 overlay of unchanged v1 task spec")
        spec = json.loads(SPEC_PATH.read_text(encoding="utf-8"))
        scene_version = "v2"
    if scene is not None and scene["schema"] != f"case2_static_scene_{scene_version}":
        raise ValueError("Task spec and scene versions must match explicitly")
    manifest_path = (ROOT / spec["manifest"]).resolve()
    if manifest_path != (CAD_ROOT / "design_manifest.json").resolve():
        raise ValueError("Expected final V2.1.1 manifest")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    scene = build_case2_static_scene(scene_version) if scene is None else scene
    result = resolve_task_frames(scene, manifest, spec)
    if overlay is not None:
        result["schema"] = "case2_resolved_task_frames_v2"
        result["scene_version"] = scene_version
        result["task_spec_version"] = "v2"
        result["input_content_sha256"]["overlay_spec"] = sha256_bytes(canonical_json_bytes(overlay))
    result["scene_input_sha256"] = dict(scene["source_sha256"])
    result["manifest_path"] = spec["manifest"]
    return result
