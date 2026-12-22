"""Endpoint-only L6/tool mount proof and narrow classification policy.

No geometry, IK solver or global contact tolerance changes. Local-boundary
arithmetic uses only the existing proxy penetration_tolerance_m, for this pair.
"""
import copy
import json
from pathlib import Path

import numpy as np
import pybullet as p

from thesis.benchmarks.case2_fanuc_proxy_pybullet import read_configs, temporary_derivative, digest
from thesis.benchmarks.case2_static_pybullet import direct_connection
from thesis.kinematics.ur5e_kinematics import origin_transform

POLICY_VERSION = "endpoint-l6-proximal-mount-v1"
PAIR = ["L6","vacuum_tool"]


def pose_matrix(position,quaternion):
    result = np.eye(4); result[:3,3] = position
    result[:3,:3] = np.array(p.getMatrixFromQuaternion(quaternion)).reshape(3,3)
    return result


def stable_link_transform(body,index):
    """World COM pose is double precision; undo the actual local inertial pose.

    getLinkState[4:6] is a reduced-precision link-frame result; do not use it
    to decide membership of a contact exactly on a millimetre margin boundary.
    """
    state = p.getLinkState(body,index,computeForwardKinematics=True)
    return pose_matrix(state[0],state[1]) @ np.linalg.inv(pose_matrix(state[2],state[3]))


def fixed_mount_chain(state):
    current = state["links"]["vacuum_tool"]
    terminal = state["links"]["L6"]
    chain = []
    while current != terminal and current >= 0:
        info = p.getJointInfo(state["body"],current)
        chain.append({"joint":info[1].decode(),"type":info[2],"link":info[12].decode(),"parent":info[16]})
        current = info[16]
    valid = current == terminal and [row["link"] for row in chain] == ["vacuum_tool","tool_site","flange"] and all(row["type"] == p.JOINT_FIXED for row in chain)
    return {"valid":valid,"chain_tool_to_L6":chain}


def classify_local_mount_point(point,proxy,tool,relative_transform,chain_valid,pair=PAIR):
    """Only the proximal mount cap against a distal L6 proxy-box face.

    The old numerical tolerance is reused solely for this contact's coordinate
    comparisons. It does not change tool/environment/robot/other-link queries.
    Ambiguous mount/stem points and all other physical relations are rejected.
    """
    tol = proxy["penetration_tolerance_m"]
    margin = proxy["bullet_collision_margin_m"]
    a = np.array(point["point_a_L6_m"])
    b = np.array(point["point_b_tool_m"])
    direction = np.array(relative_transform)[:3,2]
    matching = []
    for index,box in enumerate(proxy["links"]["L6"]["primitives"]):
        if box["type"] != "box": continue
        t = origin_transform(box["xyz_m"],box["rpy_rad"])
        local = t[:3,:3].T@(a-t[:3,3]); half = np.array(box["size_m"])/2
        normal = t[:3,:3].T@direction
        axis = int(np.argmax(np.abs(normal))); sign = 1 if normal[axis] >= 0 else -1
        if abs(local[axis]-sign*half[axis]) <= tol and all(abs(local[j]) <= half[j]+tol for j in range(3)):
            matching.append(index)
    radius = float(np.linalg.norm(b[:2]))
    stem_length = tool["flange_to_contact_m"]-tool["mount_thickness_m"]-tool["cup_height_m"]
    in_stem_envelope = radius <= tool["stem_diameter_m"]/2+margin+tol and tool["mount_thickness_m"]-margin-tol <= b[2] <= tool["mount_thickness_m"]+stem_length+margin+tol
    checks = {
        "exact_link_pair":list(pair) == PAIR,
        "fixed_documented_chain":bool(chain_valid),
        "bounded_documented_penetration":0. < -point["distance_m"] <= proxy["structural_mount_contact"]["max_penetration_m"],
        "L6_distal_proxy_face_identified":len(matching) == 1,
        "tool_proximal_mount_cap":abs(b[2]+margin) <= tol,
        "inside_mount_radial_envelope":radius <= tool["mount_diameter_m"]/2+margin+tol,
        "outside_stem_envelope":not bool(in_stem_envelope),
    }
    checks = {key:bool(value) for key,value in checks.items()}
    allowed = all(checks.values())
    return {"allowed":allowed,"checks":checks,"failed_checks":[k for k,v in checks.items() if not v],
            "inferred_L6_proxy_primitive_indices":matching,
            "inferred_tool_primitive_index":0 if checks["tool_proximal_mount_cap"] and checks["outside_stem_envelope"] else None,
            "existing_local_boundary_tolerance_m":tol,
            "existing_max_penetration_m":proxy["structural_mount_contact"]["max_penetration_m"],
            "existing_mount_axial_region_with_margin_m":[-margin,tool["mount_thickness_m"]+margin]}


def mount_contact_details(state,proxy,tool):
    body = state["body"]
    ia,ib = (state["links"][name] for name in PAIR)
    l6,tool_t = stable_link_transform(body,ia),stable_link_transform(body,ib)
    relative = np.linalg.inv(l6)@tool_t
    chain = fixed_mount_chain(state)
    legacy = p.getLinkState(body,ib,computeForwardKinematics=True)
    legacy_t = pose_matrix(legacy[4],legacy[5])
    points = p.getClosestPoints(body,body,proxy["self_collision_query_distance_m"],linkIndexA=ia,linkIndexB=ib)
    rows = []
    for raw in points:
        local = {}
        for label,value in (("a",raw[5]),("b",raw[6])):
            for frame,t in (("L6",l6),("tool",tool_t)):
                local[f"point_{label}_{frame}_m"] = (np.linalg.inv(t)@[*value,1])[:3].tolist()
        row = {**local,"distance_m":raw[8],"penetration_m":max(0.,-raw[8]),"link_indices":[raw[3],raw[4]],
               "point_a_world_m":list(raw[5]),"point_b_world_m":list(raw[6]),
               "legacy_point_b_tool_m":(np.linalg.inv(legacy_t)@[*raw[6],1])[:3].tolist(),
               "backend_collision_shape_indices":None,
               "shape_index_note":"getClosestPoints supplies link indices, not child-shape indices; inferred indices refer to ordered URDF/config primitives, not backend shape IDs"}
        z = row["legacy_point_b_tool_m"][2]
        row["legacy_checks"] = {"depth_within_5_1_mm":row["penetration_m"] <= proxy["structural_mount_contact"]["max_penetration_m"],
                                "tool_z_inside_documented_slab":-proxy["bullet_collision_margin_m"] <= z <= tool["mount_thickness_m"]+proxy["bullet_collision_margin_m"]}
        row["query_state"] = "penetrating" if raw[8] < -proxy["penetration_tolerance_m"] else "numerical_touch" if raw[8] <= proxy["penetration_tolerance_m"] else "separated_closest_points"
        row["legacy_failure_reasons"] = [name for name,passed in row["legacy_checks"].items() if not passed] if row["query_state"] == "penetrating" else []
        row["proposed_mount_classification"] = classify_local_mount_point(row,proxy,tool,relative,chain["valid"])
        rows.append(row)
    penetrating = [row for row in rows if row["distance_m"] < -proxy["penetration_tolerance_m"]]
    allowed = bool(penetrating) and all(row["proposed_mount_classification"]["allowed"] for row in penetrating)
    return {"policy_version":POLICY_VERSION,"pair":PAIR,"T_L6_vacuum_tool":relative.tolist(),"fixed_chain":chain,
            "contacts":rows,"penetrating_contact_count":len(penetrating),"documented_mount_only":allowed,
            "classification_reason":"All penetrating witnesses belong uniquely to L6 distal box / tool proximal mount cap within existing depth and margin bounds" if allowed else "At least one witness or chain fails narrow mount proof; retain unexpected",
            "shape_definitions":{"L6":proxy["links"]["L6"]["primitives"],
                                 "vacuum_tool":[{"index":0,"kind":"mount_cylinder","radius_m":tool["mount_diameter_m"]/2,"z_range_m":[0,tool["mount_thickness_m"]]},
                                                {"index":1,"kind":"stem_cylinder","radius_m":tool["stem_diameter_m"]/2,"z_range_m":[tool["mount_thickness_m"],tool["flange_to_contact_m"]-tool["cup_height_m"]]}]}}


def corrected_endpoint_self_report(state,legacy_report):
    """Only replace the exact L6/tool row after a shape-local physical proof."""
    proxy,_ = read_configs()
    root = Path(__file__).resolve().parents[3]
    tool = json.loads((root/"assets/case2/fanuc_proxy/v2/fanuc_vacuum_tool_v2.json").read_text())
    details = mount_contact_details(state,proxy,tool)
    report = copy.deepcopy(legacy_report)
    for row in report["pairs"]:
        if row["pair"] != PAIR: continue
        row["legacy_endpoint_classification"] = row["classification"]
        if details["penetrating_contact_count"]:
            row["classification"] = "documented_flange_padding_mount_only" if details["documented_mount_only"] else "unexpected"
        row["endpoint_mount_policy_version"] = POLICY_VERSION
        row["stable_mount_contact_proof"] = details
    report["unexpected_pairs"] = [row["pair"] for row in report["pairs"] if row["classification"] == "unexpected"]
    return report


def replay_recorded_contacts(report_path,source_urdf,source_zip):
    """Replay saved joints only: no call to either IK solver."""
    from thesis.benchmarks.case2_endpoint_ik import home_helpers,set_joints
    report_path = Path(report_path)
    original = json.loads(report_path.read_text())
    proxy,_ = read_configs()
    root = Path(__file__).resolve().parents[3]
    tool_path = root/"assets/case2/fanuc_proxy/v2/fanuc_vacuum_tool_v2.json"
    tool = json.loads(tool_path.read_text())
    selected = [row for row in original["endpoints"] if row["layout"] == "opposite" and row["variant"] == "nominal" and (row["task"],row["endpoint"]) in (("P1","pre_grasp"),("P2","grasp"),("P4","pre_grasp"))]
    reference = next(row for row in original["endpoints"] if row["layout"] == "opposite" and row["variant"] == "nominal" and row["task"] == "P1" and row["endpoint"] == "grasp")
    proofs = []
    with temporary_derivative(source_urdf,source_zip,tool_config_path=tool_path) as (path,metadata):
        directory = path.parent
        with direct_connection() as client:
            state = home_helpers().load_home_robots("opposite",path,client)["Fanuc"]
            for endpoint in selected+[reference]:
                for trial in endpoint["attempts"]:
                    saved = next((row for row in trial.get("collisions",{}).get("self_collision",{}).get("pairs",[]) if row.get("pair") == PAIR),None)
                    if saved is None: continue
                    if endpoint is reference and saved["classification"] != "documented_flange_padding_mount_only": continue
                    set_joints(state,trial["joints"]);p.performCollisionDetection()
                    details = mount_contact_details(state,proxy,tool)
                    old = next(row for row in home_helpers().fanuc_self_report(state)["pairs"] if row["pair"] == PAIR)
                    proofs.append({"task":endpoint["task"],"endpoint":endpoint["endpoint"],"seed_index":trial.get("seed_index"),"joints_rad":trial["joints"],
                                   "documented_reference":endpoint is reference,"saved_classification":saved["classification"],"replayed_legacy_classification":old["classification"],
                                   "recorded_FK_residual":trial["FK_residual"],**details})
                    if endpoint is reference: break
    reviewed = [row for row in proofs if not row["documented_reference"]]
    return {"schema":"case2_L6_mount_contact_replay_v1","policy_version":POLICY_VERSION,"layout":"opposite","IK_executed":False,
            "input_report_sha256":digest(report_path),"proxy_build":metadata,"reviewed_configuration_count":len(reviewed),
            "all_reviewed_contacts_prove_mount_only":bool(reviewed) and all(row["documented_mount_only"] for row in reviewed),
            "proofs":proofs,"tool_version":tool["tool_version"],
            "region_policy":{"existing_proxy_penetration_tolerance_m":proxy["penetration_tolerance_m"],"max_mount_depth_m":proxy["structural_mount_contact"]["max_penetration_m"],
                             "scope":"Only L6 distal proxy-box face / vacuum_tool proximal adapter cap on verified fixed chain; stem and other pairs remain checked. No global tolerance introduced."},
            "cleanup":{"temporary_directory_removed":not directory.exists(),"disconnected":not bool(p.isConnected(0))}}
