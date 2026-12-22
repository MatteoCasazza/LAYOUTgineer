"""Opt-in vacuum v2 source/assembly audit: nominal frames, real tool subtree, no arm."""
import copy
import json

import numpy as np
import pybullet as p

from thesis.benchmarks import case2_cross_tool_candidates as cross
from thesis.benchmarks.case2_grasp_interfaces import disk_in_flat_region, point_records
from thesis.benchmarks.case2_task_frames import materialize_task_frames, manifest_transform, SPEC_V2_PATH
from thesis.benchmarks.case2_static_scene import object_bounds_components, bounds_overlap
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene, diagnose_snapshot
from thesis.benchmarks.case2_p6_source_fixture import integrated_design, inspect_source, STEP_M, QUERY_M

PARTS = ("P1", "P2", "P4", "P5", "P7")


def surface_check(task, record, tool):
    """Reuse the nominal analytic disk/normal validator with candidate diameter."""
    disk = disk_in_flat_region(task["grasp_transform_part_tcp"],record["natural_flat_region_local_mm"],tool)
    normal = np.array(task["source_part_world_transform"])[:3,2]
    waypoint = task["waypoints"]["grasp"]
    axis = np.array(waypoint["world_transform"])[:3,2]
    approach = np.array(waypoint["approach_axis_world"])
    dots = {"normal_dot_tcp":float(normal@axis), "normal_dot_approach":float(normal@approach), "tcp_dot_approach":float(axis@approach)}
    axes_ok = dots == {"normal_dot_tcp":-1., "normal_dot_approach":-1., "tcp_dot_approach":1.}
    return {"status":"PASS" if disk["status"].startswith("PASS") and axes_ok else "FAIL", "disk":disk,"world_axis_checks":dots,"axes_status":"PASS" if axes_ok and disk["axis_coherent"] else "FAIL"}


def tool_part_classification(link, own_part):
    return "intentional_lip_part" if own_part and link == "vacuum_lip" else "unexpected_tool_part" if own_part else "unexpected_tool_environment"


def required_installed_parts(records, pid):
    """Transitive graph predecessors, in deterministic canonical part order."""
    ancestors = set()
    def visit(name):
        for parent in records[name]["predecessors"]:
            if parent not in ancestors:
                ancestors.add(parent); visit(parent)
    visit(pid)
    return sorted(ancestors,key=lambda name:int(name[1:]))


def validated_cad_sweep(manifest_path):
    path = manifest_path.parent/"vertical_assembly_sweep_report.json"
    sweep = json.loads(path.read_text())
    if sweep["status"] != "PASS": raise ValueError("Failed CAD sweep")
    for relative,expected in sweep["input_sha256"].items():
        if cross.digest(manifest_path.parent/relative.replace(chr(92),"/")) != expected:
            raise ValueError(f"Stale CAD sweep input: {relative}")
    return path,sweep


def inspect_nominal_source(scene, task, tool_path, tool):
    return _inspect_path(scene,task,tool_path,tool)


def inspect_nominal_assembly(scene, task, tool_path, tool, records, sweep):
    return _inspect_path(scene,task,tool_path,tool,stage="assembly",records=records,cad_sweep=sweep)


def _inspect_path(scene, task, tool_path, tool, stage="source", records=None, cad_sweep=None):
    """Shared tool/part queries; assembly uses exact prior STEP sample offsets."""
    if (tool["site_mount_xyz_m"] != [0,0,0] or tool["site_mount_rpy_rad"] != [0,0,0]
            or tool["tcp_lateral_offset_m"] != [0,0] or tool["tcp_rpy_rad"] != [0,0,0]):
        raise ValueError("Expected validated identity v2 mount/TCP conventions")
    pid = task["part"]
    allowed_parts = (*PARTS,"P6") if stage == "assembly" else PARTS
    if pid not in allowed_parts:
        raise ValueError("Expected one of the five nominal vacuum parts")
    with direct_connection() as client:
        loaded = load_case2_static_scene(scene)
        ids = loaded["object_ids"]
        objects = {o["name"]:o for o in scene["physical_objects"]}
        installed = []
        cad_part = None
        if stage == "assembly":
            installed = required_installed_parts(records,pid)
            expected_goal = np.array(scene["frames"]["assembly"]) @ manifest_transform(records[pid])
            if not np.array_equal(expected_goal,task["goal_part_world_transform"]):
                raise ValueError("Task goal differs from manifest CAD sweep goal")
            if task["insertion_axis_world"] != [0.,0.,-1.]:
                raise ValueError("Expected vertical assembly -Z")
            goal_tcp = expected_goal @ task["grasp_transform_part_tcp"]
            if not np.array_equal(goal_tcp,task["waypoints"]["place"]["world_transform"]):
                raise ValueError("Place TCP differs from part attachment")
            pre_tcp = np.array(task["waypoints"]["pre_place"]["world_transform"])
            delta = pre_tcp[:3,3]-goal_tcp[:3,3]
            if not (np.array_equal(pre_tcp[:3,:3],goal_tcp[:3,:3]) and np.array_equal(delta[:2],[0.,0.]) and delta[2] > 0.):
                raise ValueError("PRE to PLACE must be a fixed-orientation vertical -Z insertion")
            cad_part = next(row for row in cad_sweep["parts"] if row["part_id"] == pid)
            if cad_part["status"] != "PASS" or not set(installed) <= set(cad_part["installed_parts"]):
                raise ValueError("CAD sweep does not cover installed predecessor subset")
            for name in installed:
                parent_goal = (np.array(scene["frames"]["assembly"]) @ manifest_transform(records[name])).tolist()
                if parent_goal != scene["goal_transforms"][name]:
                    raise ValueError("Installed predecessor goal differs from manifest")
                cross.set_pose(ids[name],parent_goal)
                objects[name] = {**objects[name],"world_transform":parent_goal}
        environment_bounds = {name:object_bounds_components(obj) for name,obj in objects.items() if name != pid}
        initial_resource_poses = {name:p.getBasePositionAndOrientation(other) for name,other in ids.items()}
        body = p.loadURDF(str(tool_path),useFixedBase=True)
        links = {-1:"vacuum_tool", **{i:p.getJointInfo(body,i)[12].decode() for i in range(p.getNumJoints(body))}}
        physical = {i:name for i,name in links.items() if p.getCollisionShapeData(body,i)}
        if set(physical.values()) != {"vacuum_tool","vacuum_lip"}:
            raise ValueError("Expected full mount/stem compound plus cup lip")
        tcp_index = next(i for i,name in links.items() if name == "vacuum_tcp")
        root_from_tcp = np.eye(4); root_from_tcp[2,3] = -tool["flange_to_contact_m"]
        source = np.array(task["source_part_world_transform"])
        waypoints = task["waypoints"]
        segments = []
        paths = (("PRE_GRASP","pre_grasp","grasp"),("GRASP_OUT","grasp","retreat_pick")) if stage == "source" else (("PRE_PLACE","pre_place","place"),("PLACE_OUT","place","retreat_place"))
        for segment,start,end in paths:
            if segment == "PRE_PLACE":
                replay = {"waypoints":{"assembly_PRE":waypoints[start]["world_transform"],"assembly_PLACE":waypoints[end]["world_transform"]}}
                samples = cross.assembly_samples(replay,{"max_sample_step_m":STEP_M},cad_part)
            else:
                samples = [(i,t,0. if segment == "PLACE_OUT" else None) for i,t in cross.sampled_segment(waypoints[start]["world_transform"],waypoints[end]["world_transform"],STEP_M)]
            traces = []; first = None; unresolved = []
            for index,tcp,cad_offset in samples:
                part_t = source.copy() if stage == "source" else np.array(task["goal_part_world_transform"])
                if segment == "GRASP_OUT": part_t[:3,3] += tcp[:3,3]-np.array(waypoints["grasp"]["world_transform"])[:3,3]
                if segment == "PRE_PLACE":
                    if cad_offset is None:
                        part_t[:3,3] += tcp[:3,3]-np.array(waypoints["place"]["world_transform"])[:3,3]
                    else:
                        part_t[2,3] += cad_offset*.001
                cross.set_pose(ids[pid],part_t)
                cross.set_pose(body,tcp@root_from_tcp)
                p.performCollisionDetection()
                queries = []; violations = []; unknown = []
                for i,link in physical.items():
                    for name,other in ids.items():
                        points = p.getClosestPoints(body,other,QUERY_M,linkIndexA=i)
                        hits = [x for x in points if x[8] <= 0.]
                        classification = tool_part_classification(link,name == pid) if hits else "separated_or_no_points"
                        if points: queries.append({"pair":[link,name],"classification":classification,"points":point_records(points)})
                        if hits and classification.startswith("unexpected"):
                            violations.append({"pair":[link,name],"classification":classification,"distance_m":min(x[8] for x in hits)})
                # Concave/concave emptiness is not evidence: prove separation with
                # actual geometry bounds or leave the pair unresolved (never PASS).
                part_bounds = object_bounds_components(objects[pid],part_t)
                for name,other in ids.items():
                    if name == pid: continue
                    env_bounds = environment_bounds[name]
                    if all(np.any(bounds_overlap(a,b) <= 0) for a in part_bounds for b in env_bounds): continue
                    points = p.getClosestPoints(ids[pid],other,QUERY_M)
                    cad_covered = stage == "assembly" and name in installed and cad_offset is not None
                    support = records[pid]["seating_retention"].get("support_part") if stage == "assembly" else None
                    classification = "intentional_final_seating_CAD_reference" if cad_covered and cad_offset == 0. and name == support else "CAD_exact_sample_clearance" if cad_covered else "overlapping_part_bounds"
                    queries.append({"pair":[pid,name],"classification":classification,"points":point_records(points),"replayed_cad_offset_mm":cad_offset})
                    if cad_covered:
                        # Not a blanket allowlist: exact unchanged STEP pose, hash-
                        # checked zero-positive-volume sample and predecessor subset.
                        continue
                    if objects[name]["geometry"]["kind"] == "mesh":
                        unknown.append({"pair":[pid,name],"classification":"unresolved_concave_pair"})
                    elif any(x[8] <= 0. for x in points):
                        violations.append({"pair":[pid,name],"classification":"unexpected_part_environment","distance_m":min(x[8] for x in points)})
                    elif not points:
                        unknown.append({"pair":[pid,name],"classification":"unresolved_primitive_pair"})
                state = p.getLinkState(body,tcp_index,computeForwardKinematics=True)
                trace = {"sample":index,"tcp_world_transform":tcp.tolist(),"actual_tcp_position_m":list(state[4]),
                         "tcp_position_residual_m":(np.array(state[4])-tcp[:3,3]).tolist(),"part_world_transform":part_t.tolist(),
                         "vacuum_state":"on" if segment in ("GRASP_OUT","PRE_PLACE") else "off_after_place" if segment == "PLACE_OUT" else "off_until_grasp",
                         "replayed_cad_offset_mm":cad_offset,
                         "queries":queries,"violations":violations,"unresolved_pairs":unknown}
                if violations and first is None: first = {"segment":segment,"sample":index,**violations[0]}
                if unknown: unresolved.append({"sample":index,"pairs":unknown})
                traces.append(trace)
            segments.append({"name":segment,"status":"PASS" if first is None and not unresolved else "FAIL",
                             "sample_count":len(samples),"actual_max_step_m":max(float(np.linalg.norm(b[:3,3]-a[:3,3])) for (_,a,_),(_,b,_) in zip(samples,samples[1:])),
                             "first_collision":first,"unresolved_pairs":unresolved,"samples":traces})
        grasp = segments[0]["samples"][-1]
        grasp_result = {"status":"FAIL" if grasp["violations"] or grasp["unresolved_pairs"] else "PASS",
                        "expected_tcp_world_transform":grasp["tcp_world_transform"],"actual_tcp_position_m":grasp["actual_tcp_position_m"],
                        "queries":grasp["queries"],"violations":grasp["violations"],"unresolved_pairs":grasp["unresolved_pairs"]}
        other_poses_unchanged = all(p.getBasePositionAndOrientation(ids[name]) == initial_resource_poses[name] for name in ids if name != pid)
        result = {"part":pid,"status":"PASS" if all(s["status"] == "PASS" for s in segments) and other_poses_unchanged else "FAIL",
                  ("grasp_snapshot" if stage == "source" else "place_snapshot"):grasp_result,"stage":stage,"segments":segments,"checked_tool_links":physical,
                  "source_part_world_transform":source.tolist(),"source_scene_body_count":len(ids),"other_resources_unchanged":other_poses_unchanged,
                  "installed_parts":installed,
                  "goal_part_world_transform":task["goal_part_world_transform"],
                  "intended_final_seating":records[pid]["seating_retention"] if stage == "assembly" else None,
                  "part_clearance_authority":"Exact hash-checked CAD sweep samples for installed CAD parts; actual geometry bounds and Bullet primitive queries for other environment resources" if stage == "assembly" else "Actual geometry bounds / Bullet primitive queries",
                  "first_collision":next((s["first_collision"] for s in segments if s["first_collision"] is not None),None)}
    result["client_disconnected"] = not bool(p.isConnected(client))
    return result


def run_audit(source_urdf, source_zip):
    scene = cross.build_case2_static_scene("v2")
    frames = materialize_task_frames(scene,SPEC_V2_PATH)
    before = copy.deepcopy(frames)
    manifest_path = cross.ROOT/frames["manifest_path"]
    records = {r["id"]:r for r in json.loads(manifest_path.read_text())["parts"]}
    sweep_path,sweep = validated_cad_sweep(manifest_path)
    spec = json.loads(cross.SPEC_PATH.read_text()); tool_path = cross.ROOT/spec["tool_config"]
    tool = json.loads(tool_path.read_text())
    if tool["cup_diameter_m"] != .012: raise ValueError("Expected opt-in v2 diameter 12 mm")
    with direct_connection():
        initial = diagnose_snapshot(scene,load_case2_static_scene(scene))
    with cross.candidate_tool_urdf(source_urdf,source_zip,tool_path) as (path,metadata):
        directory = path.parent
        results = []
        for task in frames["tasks"]:
            if task["part"] not in PARTS: continue
            surface = surface_check(task,records[task["part"]],tool)
            result = inspect_nominal_source(scene,task,path,tool)
            result["surface_interface"] = surface
            result["source_status"] = "PASS" if result["status"] == surface["status"] == "PASS" else "FAIL"
            assembly = inspect_nominal_assembly(scene,task,path,tool,records,sweep)
            result["assembly"] = assembly
            result["assembly_status"] = assembly["status"]
            result["status"] = "PASS" if result["source_status"] == assembly["status"] == "PASS" else "FAIL"
            results.append(result)
        design = integrated_design()
        p6 = inspect_source(design,"Fanuc-v2",path,tool)
        candidate_task = copy.deepcopy(design["nominal_task"])
        candidate_task["grasp_transform_part_tcp"] = design["fanuc_candidate"]["grasp_part_tcp"]
        for name,reference in (("pre_place","assembly_PRE"),("place","assembly_PLACE"),("retreat_place","assembly_OUT")):
            candidate_task["waypoints"][name]["world_transform"] = design["fanuc_candidate"]["waypoints"][reference]
        p6["source_status"] = p6["status"]
        p6["assembly"] = inspect_nominal_assembly(scene,candidate_task,path,tool,records,sweep)
        p6["assembly_status"] = p6["assembly"]["status"]
        p6["status"] = "PASS" if p6["source_status"] == p6["assembly_status"] == "PASS" else "FAIL"
    if frames != before: raise RuntimeError("Audit mutated task frames")
    return {"schema":"case2_vacuum_v2_source_assembly_audit_v2","scene_version":"v2","task_spec_version":"v2",
            "tool_version":tool["tool_version"],"cup_diameter_m":tool["cup_diameter_m"],"activation":"candidate_only_no_default_change",
            "status":"PASS" if all(r["status"] == "PASS" for r in results) and p6["status"] == "PASS" else "FAIL",
            "source_status":"PASS" if all(r["source_status"] == "PASS" for r in results) and p6["source_status"] == "PASS" else "FAIL",
            "assembly_status":"PASS" if all(r["assembly_status"] == "PASS" for r in results) and p6["assembly_status"] == "PASS" else "FAIL",
            "nominal_part_results":results,"P6_lateral_X_minus_reference":p6,"initial_scene_status":initial["status"],
            "sample_step_max_m":STEP_M,"query_distance_m":QUERY_M,"proxy_build":metadata,
            "input_sha256":{**scene["source_sha256"],str(tool_path.relative_to(cross.ROOT)):cross.digest(tool_path),str(SPEC_V2_PATH.relative_to(cross.ROOT)):cross.digest(SPEC_V2_PATH)},
            "frame_input_sha256":frames["input_content_sha256"],
            "cad_sweep_reference":{"path":sweep_path.relative_to(cross.ROOT).as_posix(),"sha256":cross.digest(sweep_path),"status":sweep["status"],"policy":"Exact prior sample offsets only; no interpolation of CAD evidence. Nominal part pose retained after release."},
            "task_summary":[{"part":r["part"],"source_status":r["source_status"],"assembly_status":r["assembly_status"],"overall_status":r["status"],"first_source_collision":r["first_collision"],"first_assembly_collision":r["assembly"]["first_collision"]} for r in results]+[{"part":"P6","grasp":"X- lateral candidate","source_status":p6["source_status"],"assembly_status":p6["assembly_status"],"overall_status":p6["status"],"first_source_collision":next((s["first_collision"] for s in p6["segments"] if s["first_collision"] is not None),None),"first_assembly_collision":p6["assembly"]["first_collision"]}],
            "cleanup":{"temporary_directory_removed":not directory.exists(),"clients_disconnected":not bool(p.isConnected(0))},
            "validation_scope":{"geometric_disk_and_axes":"evaluated","source_tool_geometry":"sampled","assembly_tool_geometry":"sampled","suction_holding":"not_validated","payload":"not_validated","IK":"not_evaluated","motion_feasibility":"not_evaluated"},
            "limits":["Only full candidate v2 tool subtree; no Fanuc arm loaded, no IK, reachability or source-out to assembly-pre transfer check.",
                      "Static sampled source/assembly geometry only, at most 1 mm per step; no continuous collision certificate or simulation stepping.",
                      "Source: other objects stay at scene-v2 source poses. Assembly: transitive graph predecessors at nominal goals, others at source. P7 has all P1-P6 installed; P0 remains fixed.",
                      "Only vacuum lip / own part tool contact intentional. Final part seating follows manifest and exact CAD evidence. Mount/stem/other resources have no contact exceptions. Native margins unchanged; original signed distances, no epsilon or rounding.",
                      "Analytic disk/plane check establishes nominal lip surface interface; raw Bullet closest points are reported separately, including positive numerical residuals.",
                      "No suction seal, force, material, mass, payload, contact dynamics, arm motion feasibility or eligibility certification. No default v1, CAD, frame or assignment changes."]}
