"""Case 2 DIRECT endpoint IK audit. No motion planning or eligibility changes."""
import copy
from functools import lru_cache
import json
import importlib.metadata
import math
from pathlib import Path
import runpy
from types import SimpleNamespace

import numpy as np
import pybullet as p

from thesis.benchmarks.case2_oriented_fixture_separation import certificate as oriented_fixture_certificate
from thesis.benchmarks.case2_static_scene import ROOT, build_case2_static_scene, object_bounds_components, bounds_overlap
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
from thesis.benchmarks.case2_task_frames import materialize_task_frames, SPEC_V2_PATH, WAYPOINTS
from thesis.benchmarks.case2_p6_source_fixture import integrated_design
from thesis.benchmarks.case2_vacuum_v2_source_audit import required_installed_parts, validated_cad_sweep
from thesis.benchmarks.case2_cross_tool_candidates import set_pose
from thesis.benchmarks.case2_fanuc_proxy_pybullet import temporary_derivative, read_configs, digest
from thesis.benchmarks.case2_grasp_interfaces import link_transform
from thesis.benchmarks.case2_fanuc_mount_contact import corrected_endpoint_self_report, POLICY_VERSION as MOUNT_POLICY_VERSION
from thesis.benchmarks.industrial_kitting_pybullet import transform_to_pose
from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG as UR_CFG
from thesis.kinematics.ur5e_analytic_ik import solve_tcp_ik, expand_solution_with_joint_limits, evaluate_solution_against_tcp
from thesis.kinematics.ur5e_kinematics import forward_kinematics_tcp, origin_transform

FOUND = "collision_free_solution_found"
COLLISION = "ik_solution_in_collision"
NOT_FOUND = "no_solution_found_with_search"
ERROR = "configuration_error"
SEARCH = {"position_tolerance_m":1e-4,"orientation_tolerance_rad":1e-3,
          "mapping_fk_position_tolerance_m":2e-6,"mapping_fk_orientation_tolerance_rad":2e-5,
          "fanuc_rng_seed":1701,"fanuc_random_seed_count":24,"fanuc_max_iterations_per_seed":500,
          "fanuc_residual_threshold":1e-9,"fanuc_joint_damping":.05,"fanuc_refinement_iterations":500,
          "fanuc_refinement_policy":"Bounded/nullspace proposal followed by unconstrained DLS refinement to remove rest-pose bias; accept only FK-checked exact in-limit 2pi equivalent representations",
          "ur5e_singular_q6_des_rad":[0.,math.pi/2,-math.pi/2,math.pi],
          "joint_limit_policy":"Exact inclusive URDF limits, no joint-limit tolerance; no clamping accepted solutions",
          "ur5e_representation_policy":"All analytic geometric branches; all in-limit 2pi representations enumerated, nearest HOME representation checked per branch (same geometry)",
          "fanuc_stop_policy":"HOME, limit midpoint, then seeded uniform interior seeds; stop only on first FK-valid collision-free solution; otherwise exhaust all seeds"}


@lru_cache(maxsize=1)
def home_helpers():
    return SimpleNamespace(**runpy.run_path(str(ROOT/"scripts/case2/diagnostics/preview_case2_dual_robot_cell.py")))


def pose_error(actual, target):
    a,b = np.array(actual),np.array(target)
    cosine = float((np.trace(a[:3,:3].T@b[:3,:3])-1)/2)
    return {"position_error_m":float(np.linalg.norm(a[:3,3]-b[:3,3])),
            "orientation_error_rad":math.acos(max(-1.,min(1.,cosine)))}


def fk_valid(error):
    return error["position_error_m"] <= SEARCH["position_tolerance_m"] and error["orientation_error_rad"] <= SEARCH["orientation_tolerance_rad"]


def in_limits(joints, limits):
    return len(joints) == len(limits) and all(math.isfinite(q) and lo <= q <= hi for q,(lo,hi) in zip(joints,limits))


def set_joints(state, joints):
    for index,value in zip(state["arm_joint_indices"],joints):
        p.resetJointState(state["body"],index,float(value),targetVelocity=0)
    p.resetBaseVelocity(state["body"],[0,0,0],[0,0,0])


def joint_limits(state):
    result = []
    for index in state["arm_joint_indices"]:
        info = p.getJointInfo(state["body"],index)
        if info[2] != p.JOINT_REVOLUTE or not info[8] < info[9]: raise ValueError("Invalid revolute joint mapping/limits")
        result.append((float(info[8]),float(info[9])))
    return result


def base_transform(layout, robot):
    pos,rpy = home_helpers().base_poses(layout)[0 if robot == "UR5e" else 1]
    result = np.eye(4); result[:3,3] = pos
    result[:3,:3] = np.array(p.getMatrixFromQuaternion(p.getQuaternionFromEuler(rpy))).reshape(3,3)
    return result


def fanuc_seeds(limits):
    low,high = np.array(limits).T
    rng = np.random.default_rng(SEARCH["fanuc_rng_seed"])
    values = [np.zeros(6),(low+high)/2]
    values += list(rng.uniform(low+.1*(high-low),high-.1*(high-low),size=(SEARCH["fanuc_random_seed_count"],6)))
    return [q.tolist() for q in values if in_limits(q,limits)]


def endpoint_tasks(scene):
    frames = materialize_task_frames(scene,SPEC_V2_PATH)
    tasks = copy.deepcopy(frames["tasks"])
    for task in tasks: task["variant"] = "nominal"
    design = integrated_design()
    task = copy.deepcopy(design["nominal_task"])
    task.update(robot="Fanuc",tool="generic-vacuum-v2-candidate",tcp_link="vacuum_tcp",variant="P6_X_minus_candidate")
    task["grasp_transform_part_tcp"] = design["fanuc_candidate"]["grasp_part_tcp"]
    mapping = dict(zip(WAYPOINTS,("source_PRE","source_GRASP","source_OUT","assembly_PRE","assembly_PLACE","assembly_OUT")))
    for name,reference in mapping.items():
        task["waypoints"][name]["world_transform"] = design["fanuc_candidate"]["waypoints"][reference]
    tasks.append(task)
    return tasks,frames


def endpoint_state(scene, task, endpoint, records):
    is_source = endpoint in ("pre_grasp","grasp","retreat_pick")
    installed = [] if is_source else required_installed_parts(records,task["part"])
    part_t = np.array(task["source_part_world_transform"] if is_source else task["goal_part_world_transform"])
    held = endpoint in ("retreat_pick","pre_place")
    if held:
        part_t = np.array(task["waypoints"][endpoint]["world_transform"]) @ np.linalg.inv(task["grasp_transform_part_tcp"])
    allowed_contact = endpoint in ("grasp","retreat_pick","pre_place","place")
    return {"installed_parts":installed,"part_world_transform":part_t.tolist(),"holding_part":held,
            "allow_tool_part_contact":allowed_contact,"is_source":is_source,"part_at_nominal_goal":endpoint in ("place","retreat_place")}


def reset_endpoint(scene,loaded,robots,task,endpoint,records):
    state = endpoint_state(scene,task,endpoint,records)
    for obj in scene["physical_objects"]:
        t = scene["goal_transforms"][obj["name"]] if obj["name"] in state["installed_parts"] else obj["world_transform"]
        if obj["name"] == task["part"]: t = state["part_world_transform"]
        set_pose(loaded["object_ids"][obj["name"]],t)
    for robot in robots.values(): set_joints(robot,robot["home_joints_rad"])
    closed = state["allow_tool_part_contact"]
    commands = task["waypoints"]["grasp"]["tool_state_after"].get("finger_positions_m",UR_CFG.gripper_open_positions) if task["robot"] == "UR5e" and closed else UR_CFG.gripper_open_positions
    for index,value in zip(UR_CFG.gripper_joint_indices,commands): p.resetJointState(robots["UR5e"]["body"],index,value,targetVelocity=0)
    other_label = "Fanuc" if task["robot"] == "UR5e" else "UR5e"
    other = robots[other_label]
    other_q = [p.getJointState(other["body"],index)[0] for index in other["arm_joint_indices"]]
    if other_q != other["home_joints_rad"]: raise RuntimeError("Other robot is not at HOME")
    state["other_robot_HOME"] = {"robot":other_label,"joint_positions_rad":other_q}
    state["tool_state"] = {"finger_positions_m":list(commands)} if task["robot"] == "UR5e" else {"vacuum":"on" if closed else "off"}
    p.performCollisionDetection()
    state["other_robot_HOME_collision"] = passive_home_collision_check(loaded,robots,task)
    return state


def part_environment(scene,loaded,robots,task,context):
    objects = {o["name"]:o for o in scene["physical_objects"]}
    pid = task["part"]
    bounds = object_bounds_components(objects[pid],context["part_world_transform"])
    issues,notes,separations = [],[],[]
    for name,obj in objects.items():
        if name == pid: continue
        transform = scene["goal_transforms"][name] if name in context["installed_parts"] else obj["world_transform"]
        env = object_bounds_components(obj,transform)
        if all(np.any(bounds_overlap(a,b) <= 0) for a in bounds for b in env): continue
        # Final, unchanged manifest pose: CAD authority applies only to product
        # pairs. Never exempt tool contact or fixture/table geometry this way.
        if context["part_at_nominal_goal"] and name in context["installed_parts"]:
            notes.append({"pair":[pid,name],"classification":"nominal_part_seating_CAD_reference"}); continue
        if name == "candidate_P6_neck" and pid == "P6" and context["is_source"]:
            # All triangles partitioned by v2 descriptor: bounds should separate
            # or touch. If positively overlapping, do not mask it as support.
            issues.append({"pair":[pid,name],"classification":"unproven_support_overlap"}); continue
        if obj["geometry"]["kind"] == "mesh":
            issues.append({"pair":[pid,name],"classification":"unresolved_concave_part_environment"}); continue
        points = p.getClosestPoints(loaded["object_ids"][pid],loaded["object_ids"][name],.01)
        hits = [x[8] for x in points if x[8] < -home_helpers().NUMERICAL_TOLERANCE_M]
        if hits: issues.append({"pair":[pid,name],"classification":"unexpected_carried_part_environment","distance_m":min(hits)})
        elif not points:
            # Only empty mesh/compound-fixture queries may use this proof.
            # Negative-distance hits above remain blocking without this branch.
            if objects[pid]["geometry"]["kind"] == "mesh" and obj["geometry"]["kind"] == "fixture_compound":
                proof = oriented_fixture_certificate(objects[pid], context["part_world_transform"], obj, transform,
                    margins_m=[p.getDynamicsInfo(loaded["object_ids"][key],-1)[11] for key in (pid,name)],
                    numerical_tolerance_m=home_helpers().NUMERICAL_TOLERANCE_M)
                if proof["qualified"]:
                    separations.append({"pair":[pid,name],"certificate":proof})
                    continue
            issues.append({"pair":[pid,name],"classification":"unresolved_primitive_part_environment"})
    other = robots["Fanuc" if task["robot"] == "UR5e" else "UR5e"]
    for name,index in home_helpers().physical_links(other).items():
        points = p.getClosestPoints(other["body"],loaded["object_ids"][pid],.01,linkIndexA=index)
        hits = [x[8] for x in points if x[8] < -home_helpers().NUMERICAL_TOLERANCE_M]
        if hits: issues.append({"pair":["other_HOME/"+name,pid],"classification":"other_robot_part_collision","distance_m":min(hits)})
    return {"unexpected":issues,"CAD_reference_contacts":notes,"oriented_separation_certificates":separations}


def intentional_task_contact(robot,link,object_name,part,enabled):
    allowed = {"robotiq_hande_left_finger","robotiq_hande_right_finger"} if robot == "UR5e" else {"vacuum_lip"}
    return bool(enabled and object_name == part and link in allowed)


def compact_contacts(row):
    """Keep raw min/count and one deepest original point; never round values."""
    row = dict(row)
    points = row.get("contact_points",[])
    if points:
        row["contact_points"] = [min(points,key=lambda point:point["distance_m"])]
        row["contact_point_storage"] = "One deepest original point; full count/min/max retained; no rounding"
    return row


def passive_home_collision_check(loaded,robots,task):
    """Check the stationary robot against this endpoint's changed piece state."""
    helper = home_helpers()
    label = "Fanuc" if task["robot"] == "UR5e" else "UR5e"
    state = robots[label]
    proxy,_ = read_configs()
    self_report = helper.ur5e_self_report(state) if label == "UR5e" else corrected_endpoint_self_report(state,helper.fanuc_self_report(state))
    issues = [{"category":"other_HOME_self","pair":pair} for pair in self_report["unexpected_pairs"]]
    contacts = []
    for name,body in loaded["object_ids"].items():
        for link in helper.physical_links(state).items():
            row = helper.pair_row(state,{"client":state["client"],"body":body},link,(name,-1),"table" if name == "table" else "environment",label,
                                  mounting_limit=proxy["structural_mount_contact"]["max_penetration_m"] if label == "Fanuc" else .0021)
            if row["classification"] != "clear_within_query":
                row = compact_contacts(row); row.update(category="other_HOME_environment",object=name)
                contacts.append(row)
                if row["classification"] == "unexpected_penetration": issues.append(row)
    return {"robot":label,"unexpected":issues,"contacts":contacts,"self_unexpected_pairs":self_report["unexpected_pairs"]}


def collision_check(scene,loaded,robots,task,context):
    helper = home_helpers()
    label = task["robot"]; active = robots[label]
    other = robots["Fanuc" if label == "UR5e" else "UR5e"]
    proxy,_ = read_configs()
    report = helper.ur5e_self_report(active) if label == "UR5e" else corrected_endpoint_self_report(active,helper.fanuc_self_report(active))
    unexpected = [{"category":"self","pair":pair} for pair in report["unexpected_pairs"]]
    contacts = []
    for name,body in loaded["object_ids"].items():
        for link in helper.physical_links(active).items():
            row = helper.pair_row(active,{"client":active["client"],"body":body},link,(name,-1),"table" if name == "table" else "environment",label,
                                  mounting_limit=proxy["structural_mount_contact"]["max_penetration_m"] if label == "Fanuc" else .0021)
            if row["classification"] == "clear_within_query": continue
            if intentional_task_contact(label,link[0],name,task["part"],context["allow_tool_part_contact"]):
                row["classification"] = "intentional_grasp_finger_or_lip_contact"
            row.update(category="robot_environment",object=name)
            row = compact_contacts(row)
            contacts.append(row)
            if row["classification"] == "unexpected_penetration": unexpected.append(row)
    for a in helper.physical_links(active).items():
        for b in helper.physical_links(other).items():
            row = helper.pair_row(active,other,a,b,"robot_robot",label)
            if row["classification"] != "clear_within_query":
                row["category"] = "robot_robot"; row = compact_contacts(row); contacts.append(row)
                if row["classification"] == "unexpected_penetration": unexpected.append(row)
    part = part_environment(scene,loaded,robots,task,context)
    unexpected.extend(part["unexpected"])
    unexpected.extend(context.get("other_robot_HOME_collision",{}).get("unexpected",[]))
    report = {**report,"queried_pair_count":len(report["pairs"]),
              "pairs":[compact_contacts(row) for row in report["pairs"] if row["classification"] not in ("clear","clear_within_query")]}
    return {"collision_free":not unexpected,"unexpected":unexpected,"contacts":contacts,"self_collision":report,"part_environment":part}


def validate_mapping(layout,robots,tool_config):
    checks = {}
    for label,state in robots.items():
        limits = joint_limits(state)
        if not in_limits(state["home_joints_rad"],limits): raise ValueError("HOME violates limits")
        tcp_name = "robotiq_hande_end" if label == "UR5e" else "vacuum_tcp"
        if state["links"].get(tcp_name) != state["tcp_link_index"]: raise ValueError("TCP mapping mismatch")
        actual = link_transform(state["body"],state["tcp_link_index"])
        base = base_transform(layout,label)
        if label == "UR5e":
            expected = base@forward_kinematics_tcp(state["home_joints_rad"])
            error = pose_error(actual,expected)
        else:
            if [state["joints"].get(f"J{i}") for i in range(1,7)] != state["arm_joint_indices"]: raise ValueError("J1-J6 mapping mismatch")
            flange = link_transform(state["body"],state["links"]["flange"])
            site = link_transform(state["body"],state["links"]["tool_site"])
            mount = origin_transform(tool_config["site_mount_xyz_m"],tool_config["site_mount_rpy_rad"])
            tool_tcp = origin_transform([*tool_config["tcp_lateral_offset_m"],tool_config["flange_to_contact_m"]],tool_config["tcp_rpy_rad"])
            expected = site@mount@tool_tcp
            error = pose_error(actual,expected)
            site_error = pose_error(flange,site)
            if site_error["position_error_m"] > SEARCH["mapping_fk_position_tolerance_m"] or site_error["orientation_error_rad"] > SEARCH["mapping_fk_orientation_tolerance_rad"]:
                raise ValueError("Flange/tool_site mismatch")
        if error["position_error_m"] > SEARCH["mapping_fk_position_tolerance_m"] or error["orientation_error_rad"] > SEARCH["mapping_fk_orientation_tolerance_rad"]:
            raise ValueError(f"{label} TCP/FK mapping mismatch: {error}")
        checks[label] = {"tcp_name":tcp_name,"tcp_index":state["tcp_link_index"],"joint_indices":state["arm_joint_indices"],
                         "joint_names":[p.getJointInfo(state["body"],i)[1].decode() for i in state["arm_joint_indices"]],"joint_limits_rad":limits,"home_joints_rad":state["home_joints_rad"],
                         "T_world_base":base.tolist(),"home_TCP_world":actual.tolist(),"mapping_fk_residual":error}
    return checks


def candidate_solutions(label,state,target,base,limits):
    """Yield all UR geometric branches, or deterministic Fanuc numerical trials."""
    if label == "UR5e":
        target_base = np.linalg.inv(base)@target
        seen = set()
        for q6 in SEARCH["ur5e_singular_q6_des_rad"]:
            for branch,solution in enumerate(solve_tcp_ik(target_base,q6_des=q6)):
                key = tuple(solution)
                if key in seen: continue
                seen.add(key)
                representations = expand_solution_with_joint_limits(solution,limits)
                if not representations:
                    yield {"branch":branch,"q6_des":q6,"joints":list(solution),"within_limits":False,"representation_count":0}; continue
                chosen = min(representations,key=lambda q:sum((a-b)**2 for a,b in zip(q,state["home_joints_rad"])))
                yield {"branch":branch,"q6_des":q6,"joints":chosen,"within_limits":True,"representation_count":len(representations),
                       "analytic_fk_residual":evaluate_solution_against_tcp(chosen,target_base)}
    else:
        position,quaternion = transform_to_pose(target)
        low,high = np.array(limits).T
        for index,seed in enumerate(fanuc_seeds(limits)):
            set_joints(state,seed)
            result = p.calculateInverseKinematics(state["body"],state["tcp_link_index"],position,quaternion,
                lowerLimits=low.tolist(),upperLimits=high.tolist(),jointRanges=(high-low).tolist(),restPoses=seed,
                jointDamping=[SEARCH["fanuc_joint_damping"]]*6,maxNumIterations=SEARCH["fanuc_max_iterations_per_seed"],
                residualThreshold=SEARCH["fanuc_residual_threshold"])
            proposal = list(result[:6])
            set_joints(state,proposal)
            refined = list(p.calculateInverseKinematics(state["body"],state["tcp_link_index"],position,quaternion,
                jointDamping=[SEARCH["fanuc_joint_damping"]]*6,maxNumIterations=SEARCH["fanuc_refinement_iterations"],
                residualThreshold=SEARCH["fanuc_residual_threshold"])[:6])
            representations = expand_solution_with_joint_limits(refined,limits)
            joints = min(representations,key=lambda q:sum((a-b)**2 for a,b in zip(q,state["home_joints_rad"]))) if representations else refined
            yield {"seed_index":index,"seed_joints_rad":seed,"proposal_joints_rad":proposal,"refined_raw_joints_rad":refined,
                   "joints":joints,"within_limits":in_limits(joints,limits),"representation_count":len(representations)}


def evaluate_endpoint(layout,scene,loaded,robots,task,endpoint,records):
    label = task["robot"]; active = robots[label]
    target = np.array(task["waypoints"][endpoint]["world_transform"])
    base = base_transform(layout,label)
    result = {"layout":layout,"robot":label,"task":task["part"],"variant":task["variant"],"endpoint":endpoint,
              "target_TCP_world":target.tolist(),"target_TCP_base":(np.linalg.inv(base)@target).tolist(),"attempts":[]}
    try:
        context = reset_endpoint(scene,loaded,robots,task,endpoint,records)
        result["piece_state"] = context
        limits = joint_limits(active)
        valid,free = [],[]
        for trial in candidate_solutions(label,active,target,base,limits):
            trial["joint_limits_rad"] = limits
            set_joints(active,trial["joints"])
            fk = link_transform(active["body"],active["tcp_link_index"])
            residual = pose_error(fk,target)
            trial["FK_TCP_world"] = fk.tolist(); trial["FK_residual"] = residual
            trial["FK_accepted"] = fk_valid(residual)
            if trial["within_limits"] and trial["FK_accepted"]:
                p.performCollisionDetection()
                trial["collisions"] = collision_check(scene,loaded,robots,task,context)
                valid.append(trial)
                if trial["collisions"]["collision_free"]: free.append(trial)
            result["attempts"].append(trial)
            if label == "Fanuc" and free: break
        result["status"] = FOUND if free else COLLISION if valid else NOT_FOUND
        result["FK_valid_solution_count"] = len(valid)
        result["collision_free_solution_count"] = len(free)
        result["solutions"] = [{"joints_rad":t["joints"],"FK_residual":t["FK_residual"],"collision_free":t["collisions"]["collision_free"]} for t in valid]
        selected = free[0] if free else valid[0] if valid else None
        result["selected_solution"] = selected["joints"] if selected else None
        result["selected_solution_residual"] = selected["FK_residual"] if selected else None
        result["search_exhausted"] = label == "UR5e" or not free
        result["first_rejected_solution_collision"] = next((t["collisions"]["unexpected"][0] for t in valid if t["collisions"].get("unexpected")),None)
        eligible_trials = [t for t in result["attempts"] if t["within_limits"]]
        result["best_search_residual"] = min((t["FK_residual"] for t in eligible_trials),key=lambda e:e["position_error_m"]+e["orientation_error_rad"],default=None)
        result["search_conclusion"] = "Solver search result only; no physical impossibility inference" if not valid else "Endpoint result only; no connecting motion checked"
    except (ValueError,RuntimeError,p.error) as exc:
        result.update(status=ERROR,error=str(exc))
    return result


def run_diagnostic(source_urdf,source_zip,mode="full",layouts=None):
    if mode not in ("smoke","full"): raise ValueError("Unknown endpoint diagnostic mode")
    helper = home_helpers()
    chosen_layouts = tuple(helper.CONFIGURATIONS if layouts is None else layouts)
    if not chosen_layouts or any(name not in helper.CONFIGURATIONS for name in chosen_layouts): raise ValueError("Unknown/empty layout selection")
    smoke_layout = chosen_layouts[0]
    source_urdf,source_zip = helper.resolve_fanuc_inputs(source_urdf,source_zip)
    scene = build_case2_static_scene("v2")
    tasks,frames = endpoint_tasks(scene)
    records = {r["id"]:r for r in json.loads((ROOT/frames["manifest_path"]).read_text())["parts"]}
    _,sweep = validated_cad_sweep(ROOT/frames["manifest_path"])
    tool_path = ROOT/json.loads((ROOT/"assets/case2/task_frames/fanuc_lateral_candidates_v2.json").read_text())["tool_config"]
    tool = json.loads(tool_path.read_text()); proxy,_ = read_configs()
    if tool["cup_diameter_m"] != .012 or tool["flange_to_contact_m"] != .08: raise ValueError("Unexpected v2 tool mapping")
    report = {"schema":"case2_endpoint_ik_direct_v1","mode":mode,"requested_layouts":list(chosen_layouts),"scene_version":"v2","task_frame_version":"v2",
              "Fanuc_tool_version":tool["tool_version"],"Fanuc_proxy_version":proxy["proxy_version"],"UR5e_tool":"existing Hand-E kitting",
              "contact_storage":"Per queried pair retain count/min/max and deepest original contact point; clear self pairs omitted with queried count preserved",
              "software":{"pybullet":importlib.metadata.version("pybullet"),"pybullet_api":p.getAPIVersion(),"numpy":np.__version__},
              "search_parameters":copy.deepcopy(SEARCH),"smoke":[],"layouts":{},"endpoints":[],
              "collision_policy":{"home_helper_tolerance_m":helper.NUMERICAL_TOLERANCE_M,"query_distance_m":helper.QUERY_DISTANCE_M,
                                  "result_definition":"collision_free_solution_found means no unexpected penetration under the recorded collision proxy/margin policy; intentional and numerical-touch contacts remain reported",
                                  "table_mount":"Reuse named bounded base/table contact policy from HOME diagnostic; no arm/table exemption",
                                  "self":"Existing UR5e parent-child + wrist/coupler exception; Fanuc L6/tool uses stable local distal-box / proximal-mount cap proof, existing 5.1 mm depth bound and existing 1e-7 m coordinate guard only for this pair; all other self pairs unchanged",
                                  "mount_policy_version":MOUNT_POLICY_VERSION,
                                  "intentional_task_contact":"Only expected fingers or vacuum_lip against own task part at grasp/held/place; no palm/flange allowance",
                                  "part_seating":"Unchanged manifest final poses use hash-checked CAD reference for installed product pairs; no empty concave-query clearance claim"},
              "limits":["Endpoint IK only; reachable endpoints do not imply connecting segments, continuous collision freedom or motion feasibility.",
                        "Fanuc numerical search exhaustion is not evidence of physical impossibility. Analytic UR singular families sampled via documented q6_des values.",
                        "Other robot stays at HOME; no coordination, IK path, planner, evaluator, scheduling, optimizer or eligibility update.",
                        "No suction holding force, payload, contact dynamics or manufacturer certification of Fanuc proxy geometry."],
              "input_sha256":{**scene["source_sha256"],tool_path.relative_to(ROOT).as_posix():digest(tool_path),SPEC_V2_PATH.relative_to(ROOT).as_posix():digest(SPEC_V2_PATH)}}
    with temporary_derivative(source_urdf,source_zip,tool_config_path=tool_path) as (path,metadata):
        temporary_dir = path.parent
        report["proxy_build"] = metadata
        # Stage 1 always runs first, in its own DIRECT scene.
        with direct_connection() as client:
            loaded = load_case2_static_scene(scene)
            robots = helper.load_home_robots(smoke_layout,path,client)
            report["smoke_mapping"] = validate_mapping(smoke_layout,robots,tool)
            for label,pid in (("UR5e","P3"),("Fanuc","P1")):
                task = next(t for t in tasks if t["robot"] == label and t["part"] == pid and t["variant"] == "nominal")
                for endpoint in ("grasp","place"):
                    report["smoke"].append(evaluate_endpoint(smoke_layout,scene,loaded,robots,task,endpoint,records))
        report["smoke_passed"] = all(r["status"] in (FOUND,COLLISION) for r in report["smoke"])
        if mode == "full" and report["smoke_passed"]:
            for layout in chosen_layouts:
                with direct_connection() as client:
                    loaded = load_case2_static_scene(scene)
                    robots = helper.load_home_robots(layout,path,client)
                    mapping = validate_mapping(layout,robots,tool)
                    report["layouts"][layout] = {"mapping":mapping,"base_poses":helper.base_poses(layout),"home_baseline":helper.inspect_configuration(layout,scene,loaded,robots)["summary"]}
                    for task in tasks:
                        for endpoint in WAYPOINTS:
                            report["endpoints"].append(evaluate_endpoint(layout,scene,loaded,robots,task,endpoint,records))
    for code_path in (Path(__file__),ROOT/"src/thesis/benchmarks/case2_fanuc_mount_contact.py",ROOT/"scripts/case2/diagnostics/preview_case2_dual_robot_cell.py",
                      ROOT/"src/thesis/kinematics/ur5e_analytic_ik.py",ROOT/"src/thesis/kinematics/ur5e_kinematics.py",
                      ROOT/UR_CFG.urdf_path):
        report["input_sha256"][code_path.relative_to(ROOT).as_posix()] = digest(code_path)
    report["cleanup"] = {"temporary_directory_removed":not temporary_dir.exists(),"clients_disconnected":not bool(p.isConnected(0))}
    report["stage2_executed"] = mode == "full" and report["smoke_passed"]
    report["summary"] = {status:sum(r["status"] == status for r in report["endpoints"]) for status in (FOUND,COLLISION,NOT_FOUND,ERROR)}
    return report
