"""DIRECT-only static dual-robot HOME diagnostic; never task feasibility."""
import argparse
import itertools
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw
import pybullet as p

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))
from thesis.benchmarks.case2_static_scene import build_case2_static_scene
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
from thesis.benchmarks.industrial_kitting_pybullet import load_robot
from thesis.benchmarks.case2_fanuc_proxy_pybullet import (
    temporary_derivative, self_collision_report, read_configs, digest,
)
from thesis.configs.case2_fanuc_vacuum_config import robot_config
from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG

POSES = {
    "side_by_side": ((-.55, -.50, .737815), (.55, -.50, 2.403778)),
    "opposite": ((-.35, -.50, .960070), (.35, .50, -2.181522)),
    "diagonal": ((-1., -.50, .463648), (1., .50, -2.677945)),
}
CONFIGURATIONS = tuple(POSES)
NUMERICAL_TOLERANCE_M = 1e-7
QUERY_DISTANCE_M = .01
UR5E_STRUCTURAL_PAIR = frozenset(("wrist_3_link", "robotiq_hande_coupler"))
LIMITATIONS = [
    "Static HOME snapshot only: not task-feasible, not reachability, IK, motion or dynamics validation.",
    "Fanuc uses versioned box collision proxy, not manufacturer-certified geometry; local over-coverage is unqualified.",
    "UR5e collision meshes use existing Bullet convex approximations; empty queries do not certify physical clearance.",
    "Source stations are the existing logical frames, not additional collision bodies.",
    "No CAD mesh/mesh collision-free claim; CAD validation and sweep remain the geometric authority for the assembled parts.",
]


def external_path(path):
    path = Path(path).expanduser().resolve()
    if path == ROOT or ROOT in path.parents:
        raise ValueError("Original Fanuc assets must remain outside the repository")
    return path


def resolve_fanuc_inputs(urdf, archive):
    paths = external_path(urdf), external_path(archive)
    if not all(path.is_file() for path in paths):
        raise ValueError(
            "Local original Fanuc assets unavailable. Supply --fanuc-urdf PATH "
            "and --fanuc-visual-zip PATH (audited external URDF and visual.zip). "
            "No original Fanuc assets are bundled or downloaded."
        )
    return paths


def base_poses(name):
    return tuple(((x, y, .75), (0., 0., yaw)) for x, y, yaw in POSES[name])


def body_mapping(body, client):
    links = {p.getBodyInfo(body, physicsClientId=client)[0].decode(): -1}
    joints, parents = {}, {}
    for index in range(p.getNumJoints(body, physicsClientId=client)):
        info = p.getJointInfo(body, index, physicsClientId=client)
        joints[info[1].decode()] = index
        links[info[12].decode()] = index
        parents[index] = info[16]
    shapes = {name: len(p.getCollisionShapeData(body, index, physicsClientId=client)) for name, index in links.items()}
    return {"client": client, "body": body, "links": links, "joints": joints,
            "parents": parents, "collision_shape_counts": shapes}


def physical_links(state):
    return {name: index for name, index in state["links"].items() if state["collision_shape_counts"][name]}


def classify_contact(category, robot, link, other_link, penetration, adjacent=False,
                     table_plane_contact=False, mounting_limit=0.):
    """Named structural exceptions only; no blanket fixed-subtree exemption."""
    if category == "self":
        if adjacent:
            return "structural_parent_child"
        if robot == "UR5e" and frozenset((link, other_link)) == UR5E_STRUCTURAL_PAIR:
            return "documented_ur5e_tool_mount"
    if category == "table":
        mount = "base_link" if robot == "UR5e" else "base"
        if link == mount and table_plane_contact and penetration <= mounting_limit:
            return "structural_table_mount"
    if penetration <= NUMERICAL_TOLERANCE_M:
        return "nominal_touch"
    return "unexpected_penetration"


def pair_row(a, b, link_a, link_b, category, robot, adjacent=False, mounting_limit=0.):
    points = p.getClosestPoints(a["body"], b["body"], QUERY_DISTANCE_M,
                               linkIndexA=link_a[1], linkIndexB=link_b[1], physicsClientId=a["client"])
    contacts = [x for x in points if x[8] <= NUMERICAL_TOLERANCE_M]
    penetration = max((max(0., -x[8]) for x in contacts), default=0.)
    classification = "clear_within_query"
    if contacts:
        table_plane = all(abs(x[6][2] - .75) <= NUMERICAL_TOLERANCE_M for x in contacts)
        classification = classify_contact(category, robot, link_a[0], link_b[0], penetration,
                                          adjacent, table_plane, mounting_limit)
    return {"links": [link_a[0], link_b[0]], "minimum_distance_m": min((x[8] for x in points), default=None),
            "contact_count": len(contacts), "max_penetration_m": penetration, "classification": classification,
            "contact_points": [{"distance_m": x[8], "point_a_world_m": list(x[5]), "point_b_world_m": list(x[6])} for x in contacts]}


def ur5e_self_report(state):
    pairs = []
    for a, b in itertools.combinations(physical_links(state).items(), 2):
        adjacent = state["parents"].get(a[1]) == b[1] or state["parents"].get(b[1]) == a[1]
        pairs.append(pair_row(state, state, a, b, "self", "UR5e", adjacent))
    return {"pairs": pairs, "unexpected_pairs": [x["links"] for x in pairs if x["classification"] == "unexpected_penetration"]}


def fanuc_self_report(state):
    """Keep v1 results and resolve mount-point roundoff in world transforms.

    The v1 classifier transforms points through Bullet float transforms. Here
    a double-precision point transform applies exactly the existing mount
    bounds, avoiding yaw-dependent classification of the same fixed contact.
    No collision shape or configured admission bound is changed.
    """
    report = self_collision_report(state)
    proxy, tool = read_configs()
    pair = proxy["structural_mount_contact"]["pair"]
    site = p.getLinkState(state["body"], state["links"]["tool_site"],
                          computeForwardKinematics=True, physicsClientId=state["client"])
    rotation = np.array(p.getMatrixFromQuaternion(site[5])).reshape(3, 3)
    for row in report["pairs"]:
        row["proxy_v1_classification"] = row["classification"]
        if row["pair"] != pair or row["classification"] != "unexpected":
            continue
        points = p.getClosestPoints(state["body"], state["body"], proxy["self_collision_query_distance_m"],
                                    linkIndexA=state["links"][pair[0]], linkIndexB=state["links"][pair[1]], physicsClientId=state["client"])
        local = [(np.array(x[6]) - site[4]) @ rotation for x in points if x[8] < -proxy["penetration_tolerance_m"]]
        row["mount_points_tool_site_m"] = [x.tolist() for x in local]
        margin = proxy["bullet_collision_margin_m"]
        if local and row["penetration_m"] <= proxy["structural_mount_contact"]["max_penetration_m"] and all(-margin <= x[2] <= tool["mount_thickness_m"] + margin for x in local):
            row["classification"] = "documented_flange_padding_mount_only"
            row["classification_note"] = "Existing bounds met with double-precision world-to-tool-site point transform; original v1 classification retained."
    report["unexpected_pairs"] = [x["pair"] for x in report["pairs"] if x["classification"] == "unexpected"]
    return report


def load_home_robots(name, fanuc_path, client):
    poses = base_poses(name)
    position, rpy = poses[0]
    transform = np.eye(4)
    transform[:3, :3] = np.array(p.getMatrixFromQuaternion(p.getQuaternionFromEuler(rpy))).reshape(3, 3)
    transform[:3, 3] = position
    ur5e = load_robot({"model": "UR5e_HandE", "world_transform": transform.tolist()})
    if ur5e < 0:
        raise RuntimeError("UR5e-Hand-E load failed")
    ur_state = body_mapping(ur5e, client)
    cfg = UR5E_HANDE_KITTING_CONFIG
    for index, angle in zip(cfg.arm_joint_indices, cfg.home_joints):
        if p.getJointInfo(ur5e, index, physicsClientId=client)[2] != p.JOINT_REVOLUTE:
            raise ValueError("Unexpected UR5e arm mapping")
        p.resetJointState(ur5e, index, angle, targetVelocity=0, physicsClientId=client)
    for index, opening in zip(cfg.gripper_joint_indices, cfg.gripper_open_positions):
        p.resetJointState(ur5e, index, opening, targetVelocity=0, physicsClientId=client)
    position, rpy = poses[1]
    fanuc = p.loadURDF(str(fanuc_path), basePosition=position,
                       baseOrientation=p.getQuaternionFromEuler(rpy), useFixedBase=True,
                       flags=p.URDF_USE_SELF_COLLISION, physicsClientId=client)
    if fanuc < 0:
        raise RuntimeError("Fanuc proxy load failed")
    fan_state = body_mapping(fanuc, client)
    fan_cfg = robot_config(fanuc_path, fan_state["joints"], fan_state["links"])
    if tuple(j for j in fan_state["joints"] if j.startswith("J")) != tuple(f"J{i}" for i in range(1, 7)):
        raise ValueError("Unexpected Fanuc J1-J6 mapping")
    for index, angle in zip(fan_cfg.arm_joint_indices, fan_cfg.home_joints):
        p.resetJointState(fanuc, index, angle, targetVelocity=0, physicsClientId=client)
    for state, config in ((ur_state, cfg), (fan_state, fan_cfg)):
        state["home_joints_rad"] = list(config.home_joints)
        state["arm_joint_indices"] = list(config.arm_joint_indices)
        state["tcp_link_index"] = config.ee_link_index
        state["actual_joint_positions"] = {joint: p.getJointState(state["body"], index, physicsClientId=client)[0] for joint, index in state["joints"].items()}
        p.resetBaseVelocity(state["body"], [0, 0, 0], [0, 0, 0], physicsClientId=client)
    return {"UR5e": ur_state, "Fanuc": fan_state}


def inspect_configuration(name, scene, loaded, robots):
    proxy, _ = read_configs()
    environment = {"robot_table": [], "robot_fixture_p0_sources": []}
    for robot_name, state in robots.items():
        for object_name, body in loaded["object_ids"].items():
            category = "table" if object_name == "table" else "environment"
            key = "robot_table" if category == "table" else "robot_fixture_p0_sources"
            for link in physical_links(state).items():
                other = {"client": state["client"], "body": body}
                # Only base_link/base at the table mounting plane, with bounded
                # proxy/mesh margin. Shoulder and arm links remain fully checked.
                limit = proxy["structural_mount_contact"]["max_penetration_m"] if robot_name == "Fanuc" else .0021
                row = pair_row(state, other, link, (object_name, -1), category, robot_name, mounting_limit=limit)
                row.update({"robot": robot_name, "object": object_name})
                environment[key].append(row)
    between = [pair_row(robots["UR5e"], robots["Fanuc"], a, b, "robot_robot", "UR5e")
               for a in physical_links(robots["UR5e"]).items() for b in physical_links(robots["Fanuc"]).items()]
    result = {"configuration": name, "base_poses": {
        label: {"position_m": pose[0], "rpy_rad": pose[1]} for label, pose in zip(robots, base_poses(name))},
        "scene_resources": loaded["resources"], "scene_frames": scene["frames"],
        "scene_input_sha256": scene["source_sha256"], "body_count": p.getNumBodies(),
        "robots": {label: {k: v for k, v in state.items() if k not in ("client", "parents")} for label, state in robots.items()},
        **environment, "robot_robot": between,
        "self_collision": {"UR5e": ur5e_self_report(robots["UR5e"]), "Fanuc": fanuc_self_report(robots["Fanuc"])}}
    result["summary"] = {
        category: {"queried_link_pairs": len(rows), "unexpected_penetration_pairs": sum(r["classification"] == "unexpected_penetration" for r in rows),
                   "structural_contact_pairs": sum(r["classification"].startswith("structural_") for r in rows),
                   "nominal_touch_pairs": sum(r["classification"] == "nominal_touch" for r in rows)}
        for category, rows in {**environment, "robot_robot": between}.items()
    }
    result["summary"]["self_unexpected_pairs"] = {label: report["unexpected_pairs"] for label, report in result["self_collision"].items()}
    return result


def screenshot(name, client, output, image_size):
    target = (0, 0, 1.15)
    canvas = Image.new("RGB", (2 * image_size, image_size + 65), "white")
    draw = ImageDraw.Draw(canvas)
    for column, (eye, up, label) in enumerate((((0, 0, 4.8), (0, 1, 0), "TOP"),
                                               ((3.1, -3.4, 2.9), (0, 0, 1), "ISOMETRIC"))):
        view = p.computeViewMatrix(eye, target, up)
        projection = p.computeProjectionMatrixFOV(45, 1, .05, 20)
        rgba = p.getCameraImage(image_size, image_size, viewMatrix=view, projectionMatrix=projection,
                                renderer=p.ER_TINY_RENDERER, physicsClientId=client)[2]
        frame = Image.fromarray(np.asarray(rgba, dtype=np.uint8).reshape(image_size, image_size, 4)).convert("RGB")
        canvas.paste(frame, (column * image_size, 35))
        draw.text((column * image_size + 10, 20), label, fill="black")
    draw.text((10, 3), f"{name} | UR5e-Hand-E + Fanuc vacuum proxy v1 | HOME", fill="black")
    draw.text((10, image_size + 45), "Static HOME only | not task feasibility | no dynamics / planning", fill="black")
    path = output / f"{name}.png"
    canvas.save(path)
    return path.name


def run(urdf, archive, output, names=CONFIGURATIONS, image_size=800):
    urdf, archive = resolve_fanuc_inputs(urdf, archive)
    output = Path(output).resolve()
    # Only ignored results outputs, never CAD or source locations.
    results = ROOT / "results"
    if results not in output.parents:
        raise ValueError("Diagnostic output must be inside ignored results/")
    if any(name not in CONFIGURATIONS for name in names) or not names:
        raise ValueError("Unknown or empty configuration selection")
    output.mkdir(parents=True, exist_ok=True)
    proxy, _ = read_configs()
    scene = build_case2_static_scene()
    configurations = []
    with temporary_derivative(urdf, archive) as (path, build):
        temporary_directory = path.parent
        for name in names:
            with direct_connection() as client:
                loaded = load_case2_static_scene(scene)
                robots = load_home_robots(name, path, client)
                p.performCollisionDetection(physicsClientId=client)
                result = inspect_configuration(name, scene, loaded, robots)
                result["preview"] = screenshot(name, client, output, image_size)
                configurations.append(result)
    report = {"schema": "case2_dual_robot_home_direct_v1", "scope": "Static HOME collision diagnostic only",
              "proxy_version": proxy["proxy_version"], "proxy_build": build,
              "ur5e_config": "UR5E_HANDE_KITTING_CONFIG; existing loader; gripper open",
              "ur5e_urdf_sha256": digest(ROOT / UR5E_HANDE_KITTING_CONFIG.urdf_path),
              "diagnostic_sha256": digest(__file__), "pybullet_api_version": p.getAPIVersion(),
              "numerical_tolerance_m": NUMERICAL_TOLERANCE_M, "query_distance_m": QUERY_DISTANCE_M,
              "table_mount_allowance": {"UR5e_base_link_m": .0021, "Fanuc_base_m": proxy["structural_mount_contact"]["max_penetration_m"], "contact_plane_z_m": .75},
              "limitations": LIMITATIONS, "configurations": configurations,
              "cleanup": {"temporary_directory_removed": not temporary_directory.exists(), "client_disconnected": not bool(p.isConnected(0)), "source_inputs_unchanged": True}}
    path = output / "dual_robot_home_report.json"
    path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return report


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    # Reuse the local-asset defaults of check_fanuc_vacuum_proxy.py; explicit
    # flags from the previous pre-layout CLI remain supported.
    parser.add_argument("--fanuc-urdf", type=Path, default=Path.home() / "Downloads/fanuc_crx_10ia_l.urdf")
    parser.add_argument("--fanuc-visual-zip", type=Path, default=Path.home() / "Downloads/visual.zip")
    parser.add_argument("--mode", choices=("direct",), default="direct")
    parser.add_argument("--configuration", choices=("all",) + CONFIGURATIONS, default="all")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "results/case2/dual_robot_home")
    parser.add_argument("--image-size", type=int, default=800)
    args = parser.parse_args()
    if not 256 <= args.image_size <= 2048:
        parser.error("Image size must be 256..2048")
    try:
        resolve_fanuc_inputs(args.fanuc_urdf, args.fanuc_visual_zip)
    except ValueError as error:
        parser.error(str(error))
    return args


def main():
    args = parse_args()
    names = CONFIGURATIONS if args.configuration == "all" else (args.configuration,)
    report = run(args.fanuc_urdf, args.fanuc_visual_zip, args.output_dir, names, args.image_size)
    for result in report["configurations"]:
        print(result["configuration"], json.dumps(result["summary"], sort_keys=True))
    print("Static HOME only; no task-feasible or collision-free certification.")
    print("Report:", args.output_dir / "dual_robot_home_report.json")
    print("Cleanup:", report["cleanup"])
    return 0  # Completed diagnostic even when collisions are observed.


if __name__ == "__main__":
    raise SystemExit(main())
