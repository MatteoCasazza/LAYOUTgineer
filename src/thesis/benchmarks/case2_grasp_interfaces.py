"""Static nominal grasp interfaces, not grasp physics or robot feasibility.

Reuse Case 1 load_robot/load_physical_object and Case 2 task-frame materialization.
No generated robot/tool/part geometry and no IK.
"""
import itertools
import json

import numpy as np
import pybullet as p

from thesis.benchmarks.case2_task_frames import materialize_task_frames, SPEC_PATH
from thesis.benchmarks.case2_static_scene import ROOT, build_case2_static_scene
from thesis.benchmarks.case2_static_pybullet import direct_connection
from thesis.benchmarks.case2_fanuc_proxy_pybullet import read_configs, TOOL_PATH
from thesis.benchmarks.industrial_kitting_pybullet import load_robot, load_physical_object, transform_to_pose
from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG
from thesis.experiments.industrial_kitting_visual_input import sha256_bytes

QUERY_DISTANCE_M = .05  # Search radius, never a contact/penetration tolerance.
PASS = "PASS nominal grasp interface"
FAIL = "FAIL nominal grasp interface"
STRUCTURAL_UR5E_PAIR = frozenset(("wrist_3_link", "robotiq_hande_coupler"))
LIMITS = [
    "Nominal geometric interfaces only: no vacuum seal, force, mass, friction, payload, deformation or dynamics simulation.",
    "No IK, reachability, motion feasibility, planning, evaluator, cell-base pose or environment clearance qualification.",
    "Hand-E is the existing UR5e kitting model; Bullet collision meshes/convex approximations and native margins are unchanged.",
    "Hand-E arm joints remain at configured HOME; entire fixed-base robot is rigidly relocated to the task TCP for an isolated interface check.",
    "Hand-E finger contact/penetration is classified as intentional and reported without a depth allowance; it is not certified physically acceptable compression.",
    "Source grasp and place are isolated snapshots of the same part/tool interface, not insertion, opening or retreat checks.",
    "Distances are original Bullet floating-point values. No rounding or epsilon is applied; query radius is not a tolerance.",
    "No contact within the query radius does not certify real-world clearance. Cross-tool eligibility remains unvalidated.",
]


def disk_in_flat_region(grasp_part_tcp, region_local_mm, tool):
    """Exact analytic projected disk bounds, with no sampled rim or epsilon."""
    g = np.asarray(grasp_part_tcp)
    x, y, z = g[:3, 3]
    xmin, xmax, ymin, ymax, plane_z = np.asarray(region_local_mm) * .001
    radius = tool["cup_diameter_m"] / 2
    residuals = {"negative_x": x-radius-xmin, "positive_x": xmax-x-radius,
                 "negative_y": y-radius-ymin, "positive_y": ymax-y-radius}
    # Rx(pi) has a sin(pi) floating residual. Report it; use unit-axis dot
    # equality for orientation, never an arbitrary angular tolerance.
    normal = np.array([0., 0., 1.])
    tcp_z = g[:3, 2]
    contact_r = np.array(p.getMatrixFromQuaternion(p.getQuaternionFromEuler(tool["contact_rpy_rad"]))).reshape(3, 3)
    contact_z = g[:3, :3] @ contact_r[:, 2]
    dot = float(normal @ tcp_z)
    contact_dot = float(normal @ contact_z)
    aligned = dot == -1. and contact_dot == 1.
    coplanar = z == plane_z
    contained = all(value >= 0. for value in residuals.values())
    return {"status": PASS if contained and aligned and coplanar else FAIL,
            "cup_diameter_m": tool["cup_diameter_m"], "center_part_m": g[:3, 3].tolist(),
            "declared_flat_region_local_mm": list(region_local_mm),
            "disk_inside_declared_region": bool(contained), "center_on_surface_plane": bool(coplanar),
            "edge_clearance_m": {k: float(v) for k, v in residuals.items()},
            "minimum_edge_clearance_m": float(min(residuals.values())),
            "surface_normal_part": normal.tolist(), "tcp_axis_part": tcp_z.tolist(),
            "normal_dot_tcp": dot, "normal_dot_contact": contact_dot,
            "normal_cross_tcp_norm": float(np.linalg.norm(np.cross(normal, tcp_z))),
            "axis_coherent": bool(aligned),
            "axis_policy": "Exact unit-axis dot comparisons in floating arithmetic; sin(pi) residual reported. No angular tolerance.",
            "scope": "Disk containment on declared planar region only; no seal, mass, force or dynamics validation"}


def point_records(points):
    return [{"distance_m": x[8], "point_a_world_m": list(x[5]), "point_b_world_m": list(x[6]),
             "normal_on_b_world": list(x[7]), "link_a": x[3], "link_b": x[4]} for x in points]


def classify_object_points(name, expected_fingers, points):
    touching = any(x[8] <= 0. for x in points)
    return ("intentional_finger_contact" if name in expected_fingers else "unexpected_robot_part_contact") if touching else "no_nonpositive_contact"


def classify_self_points(name_a, name_b, adjacent, points):
    if not any(x[8] <= 0. for x in points):
        return "no_nonpositive_contact"
    if adjacent:
        return "structural_parent_child"
    if frozenset((name_a, name_b)) == STRUCTURAL_UR5E_PAIR:
        return "documented_wrist_coupler_mount"
    return "unexpected_self_contact"


def link_transform(body, index):
    state = p.getLinkState(body, index, computeForwardKinematics=True)
    t = np.eye(4)
    t[:3, :3] = np.array(p.getMatrixFromQuaternion(state[5])).reshape(3, 3)
    t[:3, 3] = state[4]  # Link frame, not COM.
    return t


def inspect_hande(task, part_object, snapshot):
    """Existing loaders; whole-body relocation replaces IK only in this fixture-free diagnostic."""
    cfg = UR5E_HANDE_KITTING_CONFIG
    with direct_connection() as client:
        robot = load_robot({"model": "UR5e_HandE", "world_transform": np.eye(4).tolist()})
        links = {-1: p.getBodyInfo(robot)[0].decode()}
        parents = {}
        for index in range(p.getNumJoints(robot)):
            info = p.getJointInfo(robot, index)
            links[index], parents[index] = info[12].decode(), info[16]
        tcp_index = next(index for index, name in links.items() if name == task["tcp_link"])
        if tcp_index != cfg.ee_link_index:
            raise ValueError("Unexpected configured Hand-E TCP mapping")
        fingers = {links[index] for index in cfg.gripper_joint_indices}
        for index, angle in zip(cfg.arm_joint_indices, cfg.home_joints):
            p.resetJointState(robot, index, angle, targetVelocity=0)
        commands = task["waypoints"]["grasp"]["tool_state_after"]["finger_positions_m"]
        for index, value in zip(cfg.gripper_joint_indices, commands):
            p.resetJointState(robot, index, value, targetVelocity=0)
        reference_tcp = link_transform(robot, tcp_index)
        desired_tcp = np.asarray(task["waypoints"][snapshot]["world_transform"])
        base_transform = desired_tcp @ np.linalg.inv(reference_tcp)
        position, orientation = transform_to_pose(base_transform)
        p.resetBasePositionAndOrientation(robot, position, orientation)
        p.resetBaseVelocity(robot, [0, 0, 0], [0, 0, 0])
        obj = dict(part_object)
        obj["world_transform"] = task["source_part_world_transform"] if snapshot == "grasp" else task["goal_part_world_transform"]
        part = load_physical_object(obj)
        p.performCollisionDetection()
        physical = {index: name for index, name in links.items() if p.getCollisionShapeData(robot, index)}
        robot_part = []
        for index, name in physical.items():
            points = p.getClosestPoints(robot, part, QUERY_DISTANCE_M, linkIndexA=index)
            robot_part.append({"link": name, "minimum_distance_m": min((x[8] for x in points), default=None),
                               "classification": classify_object_points(name, fingers, points), "points": point_records(points)})
        self_pairs = []
        for (a, name_a), (b, name_b) in itertools.combinations(physical.items(), 2):
            points = p.getClosestPoints(robot, robot, QUERY_DISTANCE_M, linkIndexA=a, linkIndexB=b)
            adjacent = parents.get(a) == b or parents.get(b) == a
            self_pairs.append({"links": [name_a, name_b], "minimum_distance_m": min((x[8] for x in points), default=None),
                               "classification": classify_self_points(name_a, name_b, adjacent, points), "points": point_records(points)})
        unexpected_part = [x["link"] for x in robot_part if x["classification"] == "unexpected_robot_part_contact"]
        unexpected_self = [x["links"] for x in self_pairs if x["classification"] == "unexpected_self_contact"]
        contacting_fingers = {x["link"] for x in robot_part if x["classification"] == "intentional_finger_contact"}
        both_fingers = contacting_fingers == fingers
        actual_tcp = link_transform(robot, tcp_index)
        passed = both_fingers and not unexpected_part and not unexpected_self
        result = {"status": PASS if passed else FAIL, "snapshot": snapshot,
                  "expected_tcp_world_transform": desired_tcp.tolist(), "actual_tcp_world_transform": actual_tcp.tolist(),
                  "tcp_position_residual_m": (actual_tcp[:3, 3]-desired_tcp[:3, 3]).tolist(),
                  "tcp_rotation_residual_matrix": (actual_tcp[:3, :3]-desired_tcp[:3, :3]).tolist(),
                  "diagnostic_base_world_transform": base_transform.tolist(), "arm_joint_positions_rad": list(cfg.home_joints),
                  "finger_commands_m": commands, "expected_fingers": sorted(fingers), "both_fingers_in_nonpositive_contact": both_fingers,
                  "robot_part_queries": robot_part, "self_queries": self_pairs,
                  "unexpected_robot_part_links": unexpected_part, "unexpected_self_pairs": unexpected_self,
                  "policy": "Contact iff distance <= 0; penetration iff distance < 0. Both fingers must contact. No epsilon, rounding or finger depth allowance."}
    result["client_disconnected"] = not bool(p.isConnected(client))
    return result


def validate_grasp_interfaces():
    scene = build_case2_static_scene()
    frames = materialize_task_frames(scene)
    manifest = json.loads((ROOT / frames["manifest_path"]).read_text(encoding="utf-8"))
    records = {record["id"]: record for record in manifest["parts"]}
    objects = {obj["name"]: obj for obj in scene["physical_objects"]}
    _, tool = read_configs()
    results = []
    for task in frames["tasks"]:
        row = {"part": task["part"], "nominal_assignment": task["nominal_assignment"],
               "tool": task["tool"], "cross_tool_eligibility_status": "unvalidated",
               "unvalidated_alternatives": [r for r, status in task["eligibility_status_by_robot"].items() if status == "unvalidated"]}
        if task["robot"] == "Fanuc":
            row["vacuum_geometry"] = disk_in_flat_region(task["grasp_transform_part_tcp"], records[task["part"]]["natural_flat_region_local_mm"], tool)
            checks = []
            for snapshot, key in (("grasp", "source_part_world_transform"), ("place", "goal_part_world_transform")):
                normal = np.asarray(task[key])[:3, 2]
                tcp = np.asarray(task["waypoints"][snapshot]["world_transform"])[:3, 2]
                approach = np.asarray(task["waypoints"][snapshot]["approach_axis_world"])
                checks.append({"snapshot": snapshot, "surface_normal_world": normal.tolist(),
                               "normal_dot_tcp": float(normal @ tcp), "normal_dot_approach": float(normal @ approach),
                               "tcp_dot_approach": float(tcp @ approach)})
            row["world_axis_checks"] = checks
            aligned = all(x["normal_dot_tcp"] == -1. and x["normal_dot_approach"] == -1. and x["tcp_dot_approach"] == 1. for x in checks)
            row["status"] = PASS if row["vacuum_geometry"]["status"] == PASS and aligned else FAIL
        else:
            row["hande_snapshots"] = [inspect_hande(task, objects[task["part"]], snapshot) for snapshot in ("grasp", "place")]
            row["status"] = PASS if all(x["status"] == PASS for x in row["hande_snapshots"]) else FAIL
        results.append(row)
    provenance_paths = [SPEC_PATH, TOOL_PATH, ROOT / UR5E_HANDE_KITTING_CONFIG.urdf_path]
    return {"schema": "case2_nominal_grasp_interface_report_v1", "status": PASS if all(x["status"] == PASS for x in results) else FAIL,
            "task_results": results, "limits": LIMITS,
            "cross_tool_validation": "unvalidated; alternatives not ineligible; no task-spec eligibility changes",
            "query_radius_m": QUERY_DISTANCE_M, "distance_policy": "Original PyBullet floats, exact sign comparisons, no tolerances or rounding",
            "structural_self_policy_reference": "Actual parent-child topology plus existing wrist_3_link/robotiq_hande_coupler mount exception from Case 1; no blanket ancestor exclusions",
            "input_content_sha256": frames["input_content_sha256"], "scene_input_sha256": frames["scene_input_sha256"],
            "configuration_sha256": {path.relative_to(ROOT).as_posix(): sha256_bytes(path.read_bytes()) for path in provenance_paths}}
