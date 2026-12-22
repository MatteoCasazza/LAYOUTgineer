"""Opt-in shared P6 source pedestal; real tool geometry, no arm feasibility."""
import copy
import itertools
import json
from pathlib import Path

import numpy as np
import pybullet as p

from thesis.benchmarks import case2_cross_tool_candidates as cross
from thesis.benchmarks.case2_grasp_interfaces import (
    link_transform, classify_object_points, classify_self_points, point_records,
)
from thesis.benchmarks.case2_static_scene import object_bounds_components, bounds_overlap
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
from thesis.benchmarks.industrial_kitting_pybullet import load_robot, load_physical_object
from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG as HAND_E

RAISE_M = .03
BASE_DIMENSIONS_M = [.06, .05, .006]
NECK_XY_M = [.01, .008]
STEP_M = .001
QUERY_M = .01  # Query radius, never a collision tolerance.


def design_candidate():
    scene = cross.build_case2_static_scene()
    spec = json.loads(cross.SPEC_PATH.read_text())
    rows, _, nominal = cross.resolve_candidates(scene, spec)
    lateral = next(r for r in rows if r["variant_id"] == "P6_X-_raised_diagnostic_support")
    task = next(t for t in nominal["tasks"] if t["part"] == "P6")
    source = np.array(task["source_part_world_transform"])
    source[2, 3] += RAISE_M
    if source.tolist() != lateral["source_part_world"]:
        raise ValueError("Both tools must share one P6 source pose")
    hande = {}
    changes = []
    for name in ("pre_grasp", "grasp", "retreat_pick"):
        old = np.array(task["waypoints"][name]["world_transform"])
        new = old.copy(); new[:3, 3] += source[:3, 3]-np.array(task["source_part_world_transform"])[:3, 3]
        hande[name] = new.tolist()
        changes.append({"tool":"Hand-E", "frame":name, "before":old.tolist(), "after":new.tolist()})
    flat = next(r for r in rows if r["variant_id"] == "P6_X-_current_plane")
    for name in ("source_PRE", "source_GRASP", "source_OUT"):
        changes.append({"tool":"Fanuc-v2", "frame":name, "before":flat["waypoints"][name], "after":lateral["waypoints"][name]})
    table = next(o for o in scene["physical_objects"] if o["name"] == "table")
    top = np.array(table["world_transform"])[2,3]+table["geometry"]["dimensions"][2]/2
    support_top = source[2,3]
    fixtures = []
    for name, dimensions, z in (
        ("candidate_P6_base", BASE_DIMENSIONS_M, top+BASE_DIMENSIONS_M[2]/2),
        ("candidate_P6_neck", [*NECK_XY_M, support_top-top-BASE_DIMENSIONS_M[2]], (support_top+top+BASE_DIMENSIONS_M[2])/2),
    ):
        t = source.copy(); t[2,3] = z
        fixtures.append({"name":name, "role":"candidate_source_fixture", "geometry":{"kind":"box", "dimensions":dimensions}, "world_transform":t.tolist()})
    # Verify actual underside key is outside the solid neck footprint.
    obj = next(o for o in scene["physical_objects"] if o["name"] == "P6")
    vertices = cross._mesh_vertices((cross.ROOT/obj["geometry"]["visual_mesh"]).read_bytes()).reshape(-1,3)*.001
    key = vertices[vertices[:,2] < 0]
    key_clear = not len(key) or any(key[:,i].min() > NECK_XY_M[i]/2 or key[:,i].max() < -NECK_XY_M[i]/2 for i in (0,1))
    if not key_clear:
        raise ValueError("Pedestal neck intersects underside key")
    # Uniform-density geometric centroid only; no material/mass assumption for holding.
    triangles = vertices.reshape(-1,3,3)
    volumes = np.einsum("ij,ij->i", triangles[:,0], np.cross(triangles[:,1],triangles[:,2]))/6
    centroid = ((triangles.sum(axis=1)/4)*volumes[:,None]).sum(axis=0)/volumes.sum()
    projected_inside = bool(all(abs(centroid[i]) < NECK_XY_M[i]/2 for i in (0,1)))
    station = scene["source_stations"]["source_P6"]
    local = np.linalg.inv(np.array(station["world_transform"])) @ source
    return {"source_frame_update":{"source_P6_world_transform":station["world_transform"], "part_in_source_before":station["part_in_source_transform"], "part_in_source_candidate":local.tolist(), "policy":"Station frame unchanged; only P6 placement relative to source_P6 changes. Both tools derive from this one pose."},
            "scene":scene, "source_part_world":source.tolist(), "nominal_task":task,
            "hande_waypoints":hande, "fanuc_candidate":lateral, "fixtures":fixtures,
            "changed_frames":changes, "unchanged_frames":["Hand-E/pre_place", "Hand-E/place", "Hand-E/retreat_place", "Fanuc-v2/assembly_PRE", "Fanuc-v2/assembly_PLACE", "Fanuc-v2/assembly_OUT"],
            "support_design":{"source_raise_m":RAISE_M, "height_above_table_m":float(support_top-top),
                              "underside_key_clear":bool(key_clear), "uniform_density_geometric_centroid_part_m":centroid.tolist(),
                              "centroid_projection_inside_neck":projected_inside,
                              "construction":"One stepped rigid pedestal: 60x50x6 mm base plus 10x8 mm neck, nominal 27 mm above base. Base intended secured to source table; fasteners not modeled.",
                              "stability_limit":"Geometric support polygon check only; friction, tipping under tool forces, fastening and physical stability not certified."}}


def build_integrated_scene_v2():
    """Single source of support dimensions/poses remains design_candidate()."""
    design = design_candidate()  # Explicit historical v1 input, never v2 recursion.
    scene = copy.deepcopy(design["scene"])
    scene["schema"] = "case2_static_scene_v2"
    scene["scene_version"] = "v2"
    scene["base_scene_version"] = "v1"
    scene["source_stations"]["source_P6"]["part_in_source_transform"] = design["source_frame_update"]["part_in_source_candidate"]
    scene["source_stations"]["source_P6"]["footprint_dimensions_m"] = np.maximum(
        scene["source_stations"]["source_P6"]["footprint_dimensions_m"],
        design["fixtures"][0]["geometry"]["dimensions"][:2]).tolist()
    for obj in scene["physical_objects"]:
        if obj["name"] == "P6":
            obj["world_transform"] = design["source_part_world"]
            obj["bounds_partition"] = "triangle_underside_key"
    scene["physical_objects"].extend(copy.deepcopy(design["fixtures"]))
    for obj in design["fixtures"]:
        scene["frames"][obj["name"]] = obj["world_transform"]
    for names, plane in ((["table","candidate_P6_base"], design["fixtures"][0]["world_transform"][2][3]-BASE_DIMENSIONS_M[2]/2),
                         (["candidate_P6_base","candidate_P6_neck"], design["fixtures"][0]["world_transform"][2][3]+BASE_DIMENSIONS_M[2]/2),
                         (["candidate_P6_neck","P6"], design["source_part_world"][2][3])):
        scene["intended_contacts"].append({"objects":names,"surfaces":"shared P6 pedestal support planes", "contact_plane_z_m":plane})
    scene["assumptions"] = [text for text in scene["assumptions"] if not text.startswith("Source stations are logical")]
    scene["assumptions"].append("P6 uses versioned shared raised source pedestal; other sources retain v1 offsets. No dynamics or mechanical stability certification.")
    for path in (Path(__file__), cross.SPEC_PATH, cross.ROOT/"assets/case2/task_frames/task_frame_spec_v1.json"):
        scene["source_sha256"][path.relative_to(cross.ROOT).as_posix()] = cross.digest(path)
    return scene


def integrated_design():
    from thesis.benchmarks.case2_task_frames import materialize_task_frames, SPEC_V2_PATH
    design = design_candidate()
    design["scene"] = cross.build_case2_static_scene("v2")
    frames = materialize_task_frames(design["scene"],SPEC_V2_PATH)
    task = next(t for t in frames["tasks"] if t["part"] == "P6")
    if task["source_part_world_transform"] != design["source_part_world"]:
        raise ValueError("Integrated shared P6 pose differs from validated candidate")
    design["nominal_task"] = task
    design["hande_waypoints"] = {name:task["waypoints"][name]["world_transform"] for name in ("pre_grasp","grasp","retreat_pick")}
    candidate = design["fanuc_candidate"]
    # Reference the same integrated source; preserve the validated lateral grasp.
    source_tcp = np.array(task["source_part_world_transform"]) @ candidate["grasp_part_tcp"]
    delta = source_tcp[:3,3]-np.array(candidate["waypoints"]["source_GRASP"])[:3,3]
    for name in ("source_PRE","source_GRASP","source_OUT"):
        transform = np.array(candidate["waypoints"][name]); transform[:3,3] += delta
        candidate["waypoints"][name] = transform.tolist()
    candidate["source_part_world"] = task["source_part_world_transform"]
    candidate["source_condition"] = "shared_source_scene_v2"
    return design


def _load_source_design(design):
    ids = load_case2_static_scene(design["scene"])["object_ids"]
    for obj in design["fixtures"]:
        if obj["name"] not in ids:
            ids[obj["name"]] = load_physical_object(obj)
    cross.set_pose(ids["P6"],design["source_part_world"])
    return ids


def initial_fixture_check(design):
    scene = design["scene"]
    with direct_connection():
        ids = _load_source_design(design)
        supports = {o["name"]:ids[o["name"]] for o in design["fixtures"]}
        objects = {o["name"]:o for o in scene["physical_objects"]}
        queries = []
        for support in design["fixtures"]:
            for name, body in ids.items():
                if name.startswith("candidate_P6_"): continue  # Solid pedestal parts meet at a plane.
                points = p.getClosestPoints(supports[support["name"]], body, QUERY_M)
                intentional = (support["name"] == "candidate_P6_base" and name == "table") or (support["name"] == "candidate_P6_neck" and name == "P6")
                a = object_bounds_components(support)
                obj = copy.deepcopy(objects[name])
                if name == "P6": obj["world_transform"] = design["source_part_world"]
                b = object_bounds_components(obj)
                separated = all(np.any(bounds_overlap(x,y) < 0) for x in a for y in b)
                support_gap = None
                if support["name"] == "candidate_P6_base" and name == "table":
                    support_gap = float(a[0][0][2]-b[0][1][2])
                    if support_gap < 0: intentional = False
                unresolved = not intentional and not separated and not points
                bad = not intentional and not separated and (any(x[8] <= 0 for x in points) or unresolved)
                queries.append({"pair":[support["name"],name], "classification":"intentional_support" if intentional else "unexpected" if bad else "clear",
                                "actual_geometry_bounds_separated":separated, "unresolved_overlap":unresolved, "support_gap_m":support_gap, "points":point_records(points)})
        # Base/neck share a plane, no overlapping volumes by construction.
        return {"status":"FAIL" if any(q["classification"] == "unexpected" for q in queries) else "PASS",
                "queries":queries, "P6_count":sum(n == "P6" for n in ids), "support_solid_geometry":"Neck clears underside key; neck top equals main-body bottom; base below key, no positive geometric overlap."}


def inspect_source(design, kind, tool_urdf=None, tool_config=None):
    with direct_connection() as client:
        ids = _load_source_design(design)
        source_scene_body_count = p.getNumBodies()
        part = ids["P6"]
        cross.set_pose(part, design["source_part_world"])
        if kind == "Hand-E":
            robot = load_robot({"model":"UR5e_HandE", "world_transform":np.eye(4).tolist()})
            links = {-1:p.getBodyInfo(robot)[0].decode()}; parents = {}
            for i in range(p.getNumJoints(robot)):
                info = p.getJointInfo(robot,i); links[i] = info[12].decode(); parents[i] = info[16]
            for i, value in zip(HAND_E.arm_joint_indices,HAND_E.home_joints): p.resetJointState(robot,i,value)
            tcp = next(i for i,n in links.items() if n == design["nominal_task"]["tcp_link"])
            reference_inv = np.linalg.inv(link_transform(robot,tcp))
            # Real mount, palm and fingers, plus wrist flange; no relocated arm/environment claim.
            root = next(i for i,n in links.items() if n == "robotiq_hande_coupler")
            selected = {root, parents[root]}
            changed = True
            while changed:
                previous = len(selected); selected.update(i for i,parent in parents.items() if parent in selected); changed = len(selected) != previous
            physical = {i:n for i,n in links.items() if i in selected and p.getCollisionShapeData(robot,i)}
            fingers = {links[i] for i in HAND_E.gripper_joint_indices}
            w = design["hande_waypoints"]
            paths = [("PRE_GRASP",w["pre_grasp"],w["grasp"]),("GRASP_OUT",w["grasp"],w["retreat_pick"])]
        else:
            robot = p.loadURDF(str(tool_urdf),useFixedBase=True)
            links = {-1:"vacuum_tool", **{i:p.getJointInfo(robot,i)[12].decode() for i in range(p.getNumJoints(robot))}}
            physical = {i:n for i,n in links.items() if p.getCollisionShapeData(robot,i)}
            reference_inv = np.eye(4); reference_inv[2,3] = -tool_config["flange_to_contact_m"]
            fingers = {"vacuum_lip"}; parents = {i:p.getJointInfo(robot,i)[16] for i in range(p.getNumJoints(robot))}
            w = design["fanuc_candidate"]["waypoints"]
            paths = [("PRE_GRASP",w["source_PRE"],w["source_GRASP"]),("GRASP_OUT",w["source_GRASP"],w["source_OUT"])]
        segments = []
        for name,start,end in paths:
            samples = list(cross.sampled_segment(start,end,STEP_M)); traces = []; first = None
            for index,t in samples:
                active = name == "GRASP_OUT" or index == samples[-1][0]
                if kind == "Hand-E":
                    commands = design["nominal_task"]["waypoints"]["grasp"]["tool_state_after"]["finger_positions_m"] if active else HAND_E.gripper_open_positions
                    for i,v in zip(HAND_E.gripper_joint_indices,commands): p.resetJointState(robot,i,v,targetVelocity=0)
                part_t = np.array(design["source_part_world"])
                if name == "GRASP_OUT": part_t[:3,3] += t[:3,3]-np.array(start)[:3,3]
                cross.set_pose(part,part_t); cross.set_pose(robot,t @ reference_inv); p.performCollisionDetection()
                queries = []; violations = []; contacts = set()
                for i,link in physical.items():
                    for resource,body in ids.items():
                        points = p.getClosestPoints(robot,body,QUERY_M,linkIndexA=i)
                        classification = classify_object_points(link,fingers,points) if resource == "P6" else "unexpected_tool_environment" if any(x[8] <= 0 for x in points) else "clear"
                        if classification == "intentional_finger_contact": contacts.add(link)
                        if classification.startswith("unexpected"): violations.append({"pair":[link,resource],"distance_m":min(x[8] for x in points),"classification":classification})
                        if points: queries.append({"pair":[link,resource],"classification":classification,"points":point_records(points)})
                for (a,na),(b,nb) in itertools.combinations(physical.items(),2):
                    points = p.getClosestPoints(robot,robot,QUERY_M,linkIndexA=a,linkIndexB=b)
                    classification = classify_self_points(na,nb,parents.get(a)==b or parents.get(b)==a,points)
                    if points: queries.append({"pair":[na,nb],"classification":classification,"points":point_records(points)})
                    if classification == "unexpected_self_contact": violations.append({"pair":[na,nb],"distance_m":min(x[8] for x in points),"classification":classification})
                if active and contacts != fingers:
                    violations.append({"pair":[kind,"P6"],"classification":"missing_expected_contact","contacting_links":sorted(contacts)})
                # Held component rises only vertically. Initial support/key clearance was checked separately.
                gap = float(part_t[2,3]-np.array(design["source_part_world"])[2,3])
                if gap < 0: violations.append({"pair":["P6","support"],"classification":"negative_support_gap"})
                for resource,body in ids.items():
                    if resource == "P6": continue
                    if resource.startswith("candidate_P6_"):
                        points = p.getClosestPoints(part,body,QUERY_M)
                        queries.append({"pair":["P6",resource],"classification":"intentional_source_support_or_separating", "points":point_records(points)})
                        continue
                    if not cross.aabbs_separated(part,body):
                        points = cross.nonpositive_points(part,body,QUERY_M)
                        if points: violations.append({"pair":["P6",resource],"distance_m":min(x[8] for x in points),"classification":"unexpected_part_environment"})
                if violations and first is None: first = {"sample":index,"segment":name,**violations[0]}
                traces.append({"sample":index,"tcp_world_transform":t.tolist(),"part_world_transform":part_t.tolist(),"tool_active":active,"queries":queries,"violations":violations,"support_plane_gap_m":gap})
            segments.append({"name":name,"sample_count":len(samples),"first_collision":first,"status":"FAIL" if first else "PASS","samples":traces})
        result = {"status":"PASS" if all(s["status"] == "PASS" for s in segments) else "FAIL", "segments":segments,
                  "checked_tool_collision_links":list(physical.values()),"initial_part_world_transform":design["source_part_world"], "source_scene_body_count":source_scene_body_count, "source_resource_names":list(ids),
                  "scope":"Tool geometry only; UR5e HOME arm rigidly relocated as carrier for the existing Hand-E geometry; arm/environment clearance and reachability not evaluated."}
    result["client_disconnected"] = not bool(p.isConnected(client))
    return result


def run_fixture_check(source_urdf, source_zip, scene_version="v1"):
    if scene_version not in ("v1","v2"):
        raise ValueError("Unknown scene version")
    design = integrated_design() if scene_version == "v2" else design_candidate()
    initial = initial_fixture_check(design)
    hande = inspect_source(design,"Hand-E")
    spec = json.loads(cross.SPEC_PATH.read_text()); tool_path = cross.ROOT/spec["tool_config"]
    config = json.loads(tool_path.read_text())
    with cross.candidate_tool_urdf(source_urdf,source_zip,tool_path) as (path,metadata):
        directory = path.parent
        fanuc = inspect_source(design,"Fanuc-v2",path,config)
    return {"schema":"case2_p6_shared_source_fixture_candidate_v1", "scene_version":scene_version, "task_spec_version":scene_version, "activation":"scene_v2_shared_source" if scene_version == "v2" else "candidate_only_not_benchmark", "part":"P6", "source_part_world_transform":design["source_part_world"],
            "support_design":design["support_design"],"fixture_components":design["fixtures"],"initial_fixture_check":initial,
            "source_frame_update":design["source_frame_update"], "tool_results":{"Hand-E":hande,"Fanuc-v2":fanuc},"changed_frames":design["changed_frames"],"unchanged_frames":design["unchanged_frames"],
            "status":"PASS" if initial["status"] == hande["status"] == fanuc["status"] == "PASS" and design["support_design"]["centroid_projection_inside_neck"] else "FAIL",
            "eligibility":"unvalidated; nominal assignment unchanged", "sample_step_max_m":STEP_M,
            "input_sha256":{"nominal_task_spec":cross.digest(cross.ROOT/spec["nominal_task_spec_reference"]),"candidate_spec":cross.digest(cross.SPEC_PATH),"tool_config":cross.digest(tool_path),**design["scene"]["source_sha256"]},
            "proxy_build":metadata,"cleanup":{"temporary_files_removed":not directory.exists(),"disconnected":not bool(p.isConnected(0))},
            "limits":["Sampled static tool geometry, exact sign of original Bullet distances, no epsilon or rounding; native collision margins unchanged.","No IK, arm reachability, planning, evaluator, optimizer, dynamics, suction force/payload or Fanuc eligibility activation.","Hand-E opens during PRE approach, closes to existing 0.015 m per-finger command at GRASP; closed during OUT. Vacuum lip contact intentional only at P6.","Same P6 pose for both isolated alternative trials; no duplicate P6. Support/table and P6/neck contacts intentional. No assembly changes.",design["support_design"]["stability_limit"]]}
