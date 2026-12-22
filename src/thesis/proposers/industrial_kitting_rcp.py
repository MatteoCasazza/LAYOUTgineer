"""Static, repository-derived capability context; no feasibility inference."""

import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from thesis.benchmarks.industrial_kitting_layout import pose_spec_to_transform
from thesis.benchmarks.industrial_kitting_task import (
    build_industrial_kitting_benchmark_definition,
)
from thesis.benchmarks.industrial_kitting_waypoints import (
    build_industrial_kitting_waypoints,
)
from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG
from thesis.kinematics.ur5e_kinematics import origin_transform


PROFILE_VERSION = "industrial_kitting_rcp_v1"
ROOT = Path(__file__).resolve().parents[3]


def serialize_profile(profile):
    """Canonical UTF-8 JSON: sorted keys, semantic list order, no timestamps."""
    return json.dumps(profile, sort_keys=True, separators=(",", ":"),
                      ensure_ascii=True, allow_nan=False)


def profile_metadata(profile_text):
    return {
        "version": json.loads(profile_text)["version"],
        "sha256": hashlib.sha256(profile_text.encode("utf-8")).hexdigest(),
    }


def _joint_payload(joint):
    origin = joint.find("origin")
    return {
        "name": joint.attrib["name"],
        "type": joint.attrib["type"],
        "parent": joint.find("parent").attrib["link"],
        "child": joint.find("child").attrib["link"],
        "origin_xyz_m": [float(x) for x in origin.get("xyz", "0 0 0").split()],
        "origin_rpy_rad": [float(x) for x in origin.get("rpy", "0 0 0").split()],
        "axis": [float(x) for x in joint.find("axis").attrib["xyz"].split()],
        "limits": {key: float(value)
                   for key, value in joint.find("limit").attrib.items()},
    }


def build_industrial_kitting_rcp():
    """Read static configuration and compose local TCP poses without IK.

    Source poses are expressed in their station frame, destination poses in
    the tray frame. Existing world-Z approach offsets also apply in those
    frames because these resources only rotate about Z in this benchmark.
    """
    config = UR5E_HANDE_KITTING_CONFIG
    benchmark = build_industrial_kitting_benchmark_definition()
    joints = ET.parse(ROOT / config.urdf_path).getroot().findall("joint")
    by_child = {joint.find("child").attrib["link"]: joint for joint in joints}
    tcp_link = "robotiq_hande_end"
    link = tcp_link
    tcp_transform = np.eye(4)
    while link != "tool0":
        joint = by_child[link]
        if joint.attrib["type"] != "fixed":
            raise ValueError("Expected a fixed tool0-to-TCP chain.")
        origin = joint.find("origin")
        tcp_transform = origin_transform(
            [float(x) for x in origin.get("xyz", "0 0 0").split()],
            [float(x) for x in origin.get("rpy", "0 0 0").split()],
        ) @ tcp_transform
        link = joint.find("parent").attrib["link"]

    sequence = []
    for task in benchmark["task_sequence"]:
        component = benchmark["components"][task["component"]]
        manipulation = component["manipulation"]
        slot = benchmark["tray_slots"][task["destination_slot"]]
        for frame in (component["source_resource"], "tray"):
            if benchmark["resources"][frame]["fixed_pose"]["orientation_rpy"][:2] != [0.0, 0.0]:
                raise ValueError("Local RCP approach poses require horizontal resource frames.")
        if manipulation["approach_offset_world"][:2] != [0.0, 0.0]:
            raise ValueError("Local RCP approach poses require a world-Z offset.")
        grasp_in_object = pose_spec_to_transform(manipulation["grasp_tcp_in_object"])
        sequence.append({
            "component_name": task["component"],
            "source_resource": component["source_resource"],
            "destination_slot": task["destination_slot"],
            "gripper_command": manipulation["gripper_command"],
            "grasp_tcp_world_transform": (
                pose_spec_to_transform(component["pose_in_source"]) @ grasp_in_object
            ).tolist(),
            "place_tcp_world_transform": (
                pose_spec_to_transform(slot["pose_in_tray"])
                @ pose_spec_to_transform(slot["object_goal_pose_in_slot"])
                @ grasp_in_object
            ).tolist(),
        })
    # Reuse the pure waypoint builder in local coordinates, never a validator.
    local_waypoints = build_industrial_kitting_waypoints(
        benchmark, {"resolved_task": {"sequence": sequence}},
    )
    tasks = []
    for task in local_waypoints["sequence"]:
        poses = []
        for waypoint in task["waypoints"]:
            name = waypoint["local_name"]
            if name not in ("pre_grasp", "grasp", "lift", "pre_place", "place", "retreat"):
                continue
            poses.append({
                "waypoint": name,
                "role": "source_retreat" if name == "lift" else name,
                "reference_frame": (task["source_resource"]
                                    if name in ("pre_grasp", "grasp", "lift") else "tray"),
                "tcp_transform": waypoint["world_transform"],
                "gripper": waypoint["gripper"],
            })
        tasks.append({
            "component": task["component_name"],
            "source_resource": task["source_resource"],
            "destination_slot": task["destination_slot"],
            "grasp_per_finger_position_m": task["gripper_command"],
            "nominal_grasp_opening_m": 2.0 * task["gripper_command"],
            "poses": poses,
        })

    return {
        "version": PROFILE_VERSION,
        "scope": "Static model and task context only; no reachability or collision results.",
        "units": {"length": "m", "angle": "rad", "revolute_limits": "rad, rad/s, N*m",
                  "prismatic_limits": "m, m/s, N"},
        "sources": [config.urdf_path, "src/thesis/configs/robot_config.py",
                    "src/thesis/benchmarks/industrial_kitting_task.py",
                    "src/thesis/benchmarks/industrial_kitting_components.py",
                    "assets/industrial_kitting/meshes/mesh_manifest.json",
                    "src/thesis/benchmarks/industrial_kitting_layout.py",
                    "src/thesis/benchmarks/industrial_kitting_waypoints.py"],
        "robot": {
            "model": benchmark["resources"]["robot"]["model"],
            "configuration": config.name,
            "arm_joints": [_joint_payload(j) for j in joints if j.attrib["type"] == "revolute"],
            "home_joints_rad": list(config.home_joints),
            "footprint": benchmark["resources"]["robot"]["footprint"],
            "tcp": {"link": tcp_link, "reference_frame": "tool0",
                    "transform": tcp_transform.tolist()},
        },
        "gripper": {
            "joints": [_joint_payload(j) for j in joints if j.attrib["type"] == "prismatic"],
            "open_positions_m": list(config.gripper_open_positions),
            "closed_positions_m": list(config.gripper_closed_positions),
            "nominal_opening_m": sum(config.gripper_open_positions),
            "command_semantics": "Each finger position q; nominal jaw opening = 2*q.",
        },
        "task_pose_convention": "T_reference_tcp, homogeneous 4x4; source retreat is lift.",
        "tasks": tasks,
    }
