"""Static Case2 robot capability profile, with local frames and source hashes.

No layout examples, world XY/yaw placements, solver calls or physical claims.
"""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from thesis.benchmarks.case2_capability_frames_v1 import local_frames, ROOT, sha
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks.case2_reachability_preflight_v1 import VERSION as PREFLIGHT_VERSION, MODEL_PINS
from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG as UR
from thesis.kinematics.ur5e_kinematics import origin_transform, tool0_to_tcp_transform, tool0_to_ee_link_transform

from thesis.kinematics.ur5e_analytic_ik import D1, D4, D5, D6, A2, A3

VERSION = "case2_robot_capability_profile_v1"
FANUC = Path.home() / "Downloads/fanuc_crx_10ia_l.urdf"
TOOL = ROOT / "assets/case2/fanuc_proxy/v2/fanuc_vacuum_tool_v2.json"

def numbers(node, key, default="0 0 0"):
    return [float(v) for v in (node.get(key, default) if node is not None else default).split()]

def robot_description(path, stop, tcp):
    joints = ET.parse(path).getroot().findall("joint")
    by_child = {j.find("child").get("link"):j for j in joints}
    fixed = np.eye(4); link = tcp
    while link != stop:
        joint = by_child[link]
        if joint.get("type") != "fixed":raise ValueError("RCP_fixed_tool_chain_required")
        fixed = origin_transform(numbers(joint.find("origin"),"xyz"), numbers(joint.find("origin"),"rpy")) @ fixed
        link = joint.find("parent").get("link")
    chain = []
    link = stop
    while link in by_child:
        joint = by_child[link]; chain.append(joint);link = joint.find("parent").get("link")
    chain.reverse()
    return {"root_link":link,"mount_frame":stop,"tcp_link":tcp,"T_mount_TCP":fixed.tolist(),
        "kinematic_chain":[{"name":j.get("name"),"type":j.get("type"),
          "parent":j.find("parent").get("link"),"child":j.find("child").get("link"),
          "origin_xyz_m":numbers(j.find("origin"),"xyz"),"origin_rpy_rad":numbers(j.find("origin"),"rpy"),
          "axis":numbers(j.find("axis"),"xyz","1 0 0"),
          "limits":dict((k,float(v)) for k,v in j.find("limit").attrib.items()) if j.find("limit") is not None else {}}
          for j in chain]}

def fanuc_home():
    from thesis.configs.case2_fanuc_vacuum_config import robot_config
    return list(robot_config("offline-input-only", {f"J{i}":i-1 for i in range(1,7)}, {"vacuum_tcp":6}).home_joints)

def build_profile():
    frames = local_frames()
    ur = robot_description(ROOT/UR.urdf_path,"tool0","robotiq_hande_end")
    if not np.allclose(ur["T_mount_TCP"],tool0_to_tcp_transform(),atol=1e-12,rtol=0):
        raise ValueError("RCP_UR5e_TCP_model_mismatch")
    ur.update(T_tool0_ee=tool0_to_ee_link_transform().tolist(),tool="Hand-E",home_joints_rad=list(UR.home_joints),
        gripper_open_per_finger_m=list(UR.gripper_open_positions),
        tool_notice="P3/P6 grasp and qualified release remain physical validator checks; TCP is not the robot flange")
    fan = robot_description(FANUC,"tool_site","tool_site")
    tool = json.loads(TOOL.read_bytes())
    mount = origin_transform(tool["site_mount_xyz_m"],tool["site_mount_rpy_rad"])
    stem = tool["flange_to_contact_m"]-tool["mount_thickness_m"]-tool["cup_height_m"]
    if stem <= 0 or tool["padding_m"] != 0:raise ValueError("RCP_invalid_Fanuc_tool")
    lip=origin_transform([0,0,tool["mount_thickness_m"]+stem],[0,0,0])
    tip=origin_transform([*tool["tcp_lateral_offset_m"],tool["cup_height_m"]],tool["tcp_rpy_rad"])
    fan.update(tcp_link="vacuum_tcp",T_mount_TCP=(mount@lip@tip).tolist(),tool="vacuum-v2",
        tool_geometry=tool,home_joints_rad=fanuc_home(),
        T_TCP_contact=origin_transform([0,0,0],tool["contact_rpy_rad"]).tolist())
    files=[Path(__file__),ROOT/UR.urdf_path,TOOL,ROOT/"src/thesis/configs/robot_config.py",
        ROOT/"src/thesis/configs/case2_fanuc_vacuum_config.py",ROOT/"src/thesis/benchmarks/case2_fanuc_proxy_pybullet.py"]
    source={**frames["input_sha256"],**MODEL_PINS,**{p.relative_to(ROOT).as_posix():sha(p) for p in files},
        "external:fanuc_crx_10ia_l.urdf":sha(FANUC)}
    payload={"version":VERSION,"units":"m/rad","robots":{"UR5e":ur,"Fanuc":fan},
        "frame_contract":"T_world_TCP = T_world_proposed_parent @ T_parent_TCP; T_base_TCP = inverse(T_world_proposed_base) @ T_world_TCP. XY/yaw are proposed, Z values below are fixed. Local rotations are full matrices, not optional yaw hints.",
        "required_local_frames":{k:v for k,v in frames.items() if k != "input_sha256"},
        "reachability":{"preflight_version":PREFLIGHT_VERSION,
          "necessary_UR5e_P3_pre_grasp":"rho2 >= D4^2 AND sqrt(rho2-D4^2+z^2)-D5 <= abs(A2)+abs(A3)",
          "ee_transform":"ee=T_base_TCP @ inverse(robots.UR5e.T_mount_TCP) @ robots.UR5e.T_tool0_ee",
          "matrix_convention":"zero-based indices: T02=-ee[0,0]; T12=-ee[1,0]; T03=-ee[0,3]; T13=-ee[1,3]; T22=ee[2,0]; T23=ee[2,3]",
          "rho2_definition":"(D6*T12-T13)^2 + (D6*T02-T03)^2",
          "z_definition":"T23-D1-D6*T22",
          "parameters_m":{"D1":D1,"D4":D4,"D5":D5,"D6":D6,"A2":A2,"A3":A3},
          "guidance":["Check all six required waypoint orientations and TCP offsets, not just source centres or a spherical catalogue reach.",
            "Changing base yaw rotates the target in the robot frame; changing source/fixture yaw rotates local TCP orientations and offsets.",
            "A necessary reach rejection is distinct from collision, geometry unresolved, search exhaustion and timeout. Passing this bound proves none of IK, joint limits, HOME connectivity or collision-free release.",
            "HOME, tool states and explicit parking are fixed by the protocol; parked robots and installed parts remain obstacles. No parallel execution.",
            "No automatic correction, resampling or hidden trajectory reuse. Use the unchanged domain and 22-order catalogue; this profile supplies no complete layout or order solution."]},
        "input_sha256":source}
    return {"payload":payload,"sha256":fingerprint(payload),"version":VERSION}
