"""Robot-free DIRECT loader and bounded diagnostics for the Case 2 scene."""
from contextlib import contextmanager
import importlib.metadata
import itertools
from pathlib import Path
import platform

import numpy as np
from PIL import Image, ImageDraw
import pybullet as p

from thesis.benchmarks.industrial_kitting_pybullet import (
    load_physical_object, transform_to_pose, disconnect_pybullet,
)
from thesis.benchmarks.case2_static_scene import (
    ROOT, PART_NAMES, box_bounds, bounds_overlap,
    object_bounds_components, translation,
)
from thesis.experiments.industrial_kitting_visual_input import sha256_bytes

NUMERICAL_LENGTH_TOLERANCE_M = 1e-9


@contextmanager
def direct_connection():
    """Existing Case 1 loader requires exclusive default client 0."""
    if p.isConnected(0):
        raise RuntimeError("Client 0 occupied; use an isolated DIRECT process")
    client = p.connect(p.DIRECT)
    if client < 0:
        raise RuntimeError("Could not connect DIRECT")
    try:
        if client != 0:
            raise RuntimeError("Reusable loader needs default client 0")
        p.setRealTimeSimulation(0, physicsClientId=client)
        p.setGravity(0, 0, 0, physicsClientId=client)
        yield client
    finally:
        disconnect_pybullet(client)


def _load_fixture(obj):
    """New external fixture only; product meshes use the existing loader."""
    boxes = obj["geometry"]["boxes"]
    types = [p.GEOM_BOX]*len(boxes)
    halves = [[v/2 for v in b["dimensions_m"]] for b in boxes]
    centers = [b["center_fixture_m"] for b in boxes]
    collision = p.createCollisionShapeArray(shapeTypes=types, halfExtents=halves,
                                          collisionFramePositions=centers)
    visual = p.createVisualShapeArray(shapeTypes=types, halfExtents=halves,
                                     visualFramePositions=centers,
                                     rgbaColors=[[.30, .34, .38, 1]]*len(boxes))
    if collision < 0 or visual < 0:
        raise RuntimeError("Fixture shape creation failed")
    position, orientation = transform_to_pose(obj["world_transform"])
    return p.createMultiBody(baseMass=0, baseCollisionShapeIndex=collision,
                            baseVisualShapeIndex=visual, basePosition=position,
                            baseOrientation=orientation)


def load_case2_static_scene(scene):
    if not p.isConnected(0) or p.getNumBodies() != 0:
        raise RuntimeError("Load into an empty isolated DIRECT client 0")
    ids, types = {}, {}
    colors = ((.50,.53,.57,1), (.15,.45,.75,1), (.1,.6,.35,1), (.8,.4,.12,1),
              (.25,.5,.8,1), (.6,.35,.65,1), (.85,.5,.2,1), (.70,.72,.75,1))
    for obj in scene["physical_objects"]:
        name = obj["name"]
        if name in ids:
            raise ValueError(f"Duplicate physical resource: {name}")
        body = _load_fixture(obj) if obj["geometry"]["kind"] == "fixture_compound" else load_physical_object(obj)
        if body < 0:
            raise RuntimeError(f"Could not load {name}")
        ids[name], types[name] = body, obj["role"]
        if name in PART_NAMES:
            p.changeVisualShape(body, -1, rgbaColor=colors[PART_NAMES.index(name)])
    resources = {name: {"role": types[name], "body_id": body} for name,body in ids.items()}
    resources.update({name: dict(station) for name,station in scene["source_stations"].items()})
    p.performCollisionDetection()
    return {"scene_version":scene.get("scene_version","v1"), "object_ids": ids, "object_types": types, "resources": resources,
            "frames": scene["frames"], "snapshot": "source"}


def set_snapshot(scene, loaded, snapshot):
    if snapshot not in ("source", "assembled"):
        raise ValueError("Snapshot must be source or assembled")
    initial = {o["name"]: o["world_transform"] for o in scene["physical_objects"]}
    for pid in PART_NAMES[1:]:
        t = initial[pid] if snapshot == "source" else scene["goal_transforms"][pid]
        position, orientation = transform_to_pose(t)
        p.resetBasePositionAndOrientation(loaded["object_ids"][pid], position, orientation)
    p.performCollisionDetection()
    loaded["snapshot"] = snapshot


def qualify_mesh_primitive_queries(scene, loaded):
    """Known separation/contact/penetration with P1 and a removable box."""
    obj = next(o for o in scene["physical_objects"] if o["name"] == "P1")
    bounds = object_bounds_components(obj)[0]
    center = (np.asarray(bounds[0])+bounds[1])/2
    probe = None
    measured = {}
    try:
        probe = load_physical_object({"geometry": {"kind": "box", "dimensions": [.20,.20,.02]},
                                      "position": [center[0],center[1],bounds[0][2]-.020],
                                      "orientation_rpy": [0,0,0]})
        for name,gap in (("separated", .010), ("nominal_contact", 0), ("penetrating", -.002)):
            p.resetBasePositionAndOrientation(probe, [center[0],center[1],bounds[0][2]-.010-gap], [0,0,0,1])
            p.performCollisionDetection()
            points = p.getClosestPoints(loaded["object_ids"]["P1"], probe, .020)
            if not points:
                raise RuntimeError(f"Mesh/box query unsupported for qualification: {name}")
            measured[name] = {"geometric_gap_m": gap, "backend_distance_m": min(float(v[8]) for v in points)}
        if not (measured["separated"]["backend_distance_m"] > 0 >
                measured["penetrating"]["backend_distance_m"]):
            raise RuntimeError("Mesh/primitive known-case qualification failed")
        if abs((measured["separated"]["backend_distance_m"] - measured["nominal_contact"]["backend_distance_m"])-.010) > 1e-6:
            raise RuntimeError("Query distance inconsistent with known geometric shift")
        return {"status": "PASS", "cases": measured,
                "scope": "Mesh/box query qualified; no claim for concave mesh/mesh queries"}
    finally:
        if probe is not None:
            p.removeBody(probe)
        p.performCollisionDetection()


def diagnose_snapshot(scene, loaded):
    snapshot = loaded["snapshot"]
    objects = scene["physical_objects"]
    body_records, components = {}, {}
    table_bounds = object_bounds_components(objects[0])[0]
    for obj in objects:
        name, body = obj["name"], loaded["object_ids"][obj["name"]]
        transform = scene["goal_transforms"][name] if snapshot == "assembled" and name in PART_NAMES else obj["world_transform"]
        expected_position, expected_orientation = transform_to_pose(transform)
        position, orientation = p.getBasePositionAndOrientation(body)
        if not np.allclose(position, expected_position, atol=1e-9, rtol=0) or not np.allclose(orientation, expected_orientation, atol=1e-9, rtol=0):
            raise RuntimeError(f"{name}: unexpected world pose")
        components[name] = object_bounds_components(obj, transform)
        lower = np.min([b[0] for b in components[name]], axis=0)
        upper = np.max([b[1] for b in components[name]], axis=0)
        aabb = np.asarray(p.getAABB(body))
        visual = p.getVisualShapeData(body)
        collision = p.getCollisionShapeData(body, -1)
        mass = float(p.getDynamicsInfo(body, -1)[0])
        if not visual or not collision or mass != 0:
            raise RuntimeError(f"{name}: missing shape or nonzero mass")
        if name in PART_NAMES and (len(visual) != 1 or len(collision) != 1):
            raise RuntimeError(f"{name}: expected exactly one visual and collision mesh")
        size = aabb[1]-aabb[0]
        if not np.isfinite(aabb).all() or np.any(size <= 0) or np.any(np.abs(size-(upper-lower)) > .0041):
            raise RuntimeError(f"{name}: implausible metre AABB")
        if name != "table" and (np.any(lower[:2] < np.asarray(table_bounds[0])[:2]-1e-9) or
                                np.any(upper[:2] > np.asarray(table_bounds[1])[:2]+1e-9)):
            raise RuntimeError(f"{name}: outside table footprint")
        body_records[name] = {"body_id": body, "role": loaded["object_types"][name], "mass": mass,
                              "position_m": list(position), "quaternion_xyzw": list(orientation),
                              "visual_shape_count": len(visual), "collision_shape_count": len(collision),
                              "aabb_m": aabb.tolist(), "aabb_size_m": size.tolist(),
                              "geometric_bounds_m": [lower.tolist(),upper.tolist()],
                              "aabb_padding_lower_m": (lower-aabb[0]).tolist(),
                              "aabb_padding_upper_m": (aabb[1]-upper).tolist()}
    pairs, uncovered = [], []
    for a,b in itertools.combinations(loaded["object_ids"], 2):
        overlap = any(np.all(bounds_overlap(x,y) > NUMERICAL_LENGTH_TOLERANCE_M)
                      for x in components[a] for y in components[b])
        if overlap:
            # Internal assembled mesh pairs are covered only by the independent
            # CAD report, not by static concave/concave PyBullet queries.
            if snapshot == "assembled" and a in PART_NAMES and b in PART_NAMES:
                status = "not_evaluated_mesh_mesh; see final static CAD report"
                uncovered.append([a,b])
            else:
                raise RuntimeError(f"{snapshot}: unproven separation / overlapping geometric bounds: {a}, {b}")
        else:
            status = "PASS: disjoint or touching geometric component bounds"
        points = p.getClosestPoints(loaded["object_ids"][a], loaded["object_ids"][b], .005)
        contacts = p.getContactPoints(loaded["object_ids"][a], loaded["object_ids"][b])
        pairs.append({"objects": [a,b], "geometry_status": status,
                      "closest_point_count": len(points), "contact_count": len(contacts),
                      "minimum_backend_distance_m": min((float(v[8]) for v in points),default=None),
                      "distance_policy": "Backend margin distances are logged separately; no mesh/mesh collision certificate"})
    for station in scene["source_stations"].values():
        bounds = box_bounds([*station["footprint_dimensions_m"], .001], station["world_transform"])
        if any(bounds[0][i] < table_bounds[0][i] or bounds[1][i] > table_bounds[1][i] for i in (0,1)):
            raise RuntimeError("Source footprint outside table")
    return {"status": "PASS" if not uncovered else "PASS_LOAD_WITH_CAD_REFERENCE_ONLY",
            "scene_version":scene.get("scene_version","v1"), "snapshot": snapshot, "bodies": body_records, "pair_checks": pairs,
            "mesh_mesh_pairs_not_evaluated_by_pybullet": uncovered,
            "geometric_check": f"Conservative actual STL triangle/component bounds; {len(pairs)} scene pairs checked",
            "numerical_length_tolerance_m": NUMERICAL_LENGTH_TOLERANCE_M}


def capture_png(scene, loaded, view_name):
    """TinyRenderer only; logical station/frame overlays add no bodies."""
    if view_name not in ("top", "isometric"):
        raise ValueError("Unknown camera")
    eye, up = ([0,0,2.4], [0,1,0]) if view_name == "top" else ([1.05,-1.3,1.75], [0,0,1])
    target, width, height = [0,0,.77], 1200, 900
    # Fit the nominal table without changing any body or frame pose.
    dimensions = scene["physical_objects"][0]["geometry"]["dimensions"]
    framing_scale = max(1.0, dimensions[0]/1.20, dimensions[1]/.80)
    eye = (np.asarray(target) + (np.asarray(eye)-target)*framing_scale).tolist()
    view = p.computeViewMatrix(eye, target, up)
    projection = p.computeProjectionMatrixFOV(48, width/height, .05, 5*framing_scale)
    result = p.getCameraImage(width,height,viewMatrix=view,projectionMatrix=projection,
                             renderer=p.ER_TINY_RENDERER,flags=p.ER_SEGMENTATION_MASK_OBJECT_AND_LINKINDEX)
    rgb = np.asarray(result[2],dtype=np.uint8).reshape(height,width,4)[:,:,:3].copy()
    segmentation = np.asarray(result[4]).reshape(height,width)
    rgb[segmentation == -1] = [255,255,255]
    image = Image.fromarray(rgb)
    draw = ImageDraw.Draw(image)
    vp = np.asarray(projection).reshape(4,4,order="F") @ np.asarray(view).reshape(4,4,order="F")
    def project(xyz):
        clip = vp @ [*xyz,1]
        ndc = clip[:2]/clip[3]
        return ((ndc+[1,-1])*[width/2,-height/2]).tolist()
    if loaded["snapshot"] == "source":
        for name,station in scene["source_stations"].items():
            t = np.asarray(station["world_transform"])
            dx,dy = np.asarray(station["footprint_dimensions_m"])/2
            corners = [project((t @ [x,y,.0001,1])[:3]) for x,y in ((-dx,-dy),(dx,-dy),(dx,dy),(-dx,dy))]
            draw.line([tuple(v) for v in corners+[corners[0]]],fill=(80,100,170),width=1)
            draw.text(tuple(corners[-1]),name,fill=(30,40,100))
    for name in ("world", "table", "fixture", "assembly"):
        t = np.asarray(scene["frames"][name])
        start = project(t[:3,3])
        for axis,color in zip(range(3),((200,30,30),(30,150,30),(30,30,200))):
            draw.line([tuple(start),tuple(project(t[:3,3]+t[:3,axis]*.06))],fill=color,width=2)
        draw.text(tuple(start),name,fill=(20,20,20))
    draw.rectangle([0,0,width,35],fill="white")
    draw.text((10,10),f"Case 2 | {loaded['snapshot']} | {view_name} | metres | static mass=0 | no robot/dynamics",fill="black")
    return image


def provenance(scene):
    paths = [Path(__file__), ROOT/"src/thesis/benchmarks/case2_static_scene.py",
             ROOT/"src/thesis/benchmarks/industrial_kitting_pybullet.py"]
    return {"scene_version":scene.get("scene_version","v1"), "input_sha256": scene["source_sha256"],
            "loader_sha256": {f.relative_to(ROOT).as_posix(): sha256_bytes(f.read_bytes()) for f in paths},
            "pybullet_version": importlib.metadata.version("pybullet"),
            "pybullet_api_version": p.getAPIVersion(), "python": platform.python_version(),
            "limits": ["Static snapshot geometry only; no dynamics, grasp or robot motion",
                       "Concave mesh/mesh queries are not certified; empty contacts do not prove clearance",
                       "P0 retention is assumed, source stations are logical, fixture is a reference design",
                       "Fanuc/base poses remain collision-wise unvalidated: Fanuc URDF has no collision shapes"]}


def install_nominal_assembly_state(scene, loaded):
    """Install manifest-derived goals in an existing static scene; no dynamics.

    Returns expected and actual world poses at this instant. The goal matrices
    come only from build_case2_static_scene(), which composes T_W_A @ T_A_P
    after converting the manifest translations from mm to m exactly once.
    This is a state reset, not a motion or collision-freedom verification.
    """
    ids = loaded["object_ids"]
    p0_before = p.getBasePositionAndOrientation(ids["P0"])
    for body in ids.values():
        p.changeDynamics(body, -1, mass=0.0)
        p.resetBaseVelocity(body, linearVelocity=[0,0,0], angularVelocity=[0,0,0])
    set_snapshot(scene, loaded, "assembled")
    objects = {obj["name"]: obj for obj in scene["physical_objects"]}
    comparisons = {}
    for name, body in ids.items():
        expected_t = scene["goal_transforms"][name] if name in PART_NAMES else objects[name]["world_transform"]
        expected_position, expected_orientation = transform_to_pose(expected_t)
        actual_position, actual_orientation = p.getBasePositionAndOrientation(body)
        linear, angular = p.getBaseVelocity(body)
        comparisons[name] = {
            "body_id": body, "expected_world_transform": expected_t,
            "expected_world_pose": {"position_m": expected_position, "quaternion_xyzw": expected_orientation},
            "actual_world_pose": {"position_m": list(actual_position), "quaternion_xyzw": list(actual_orientation)},
            "linear_velocity_m_s": list(linear), "angular_velocity_rad_s": list(angular),
            "mass": float(p.getDynamicsInfo(body, -1)[0]),
        }
    return {"pose_comparison": comparisons, "p0_pose_before": [list(v) for v in p0_before],
            "p0_pose_after": [list(v) for v in p.getBasePositionAndOrientation(ids["P0"])],
            "snapshot": "assembled", "body_count": p.getNumBodies()}


@contextmanager
def nominal_assembly_state(scene_version="v1"):
    """Load, install and yield the nominal state; always disconnect on exit.

    Use within `with nominal_assembly_state() as state:`. Body IDs are valid
    only inside the context. The reusable Case 1 mesh loader is unchanged.
    """
    from thesis.benchmarks.case2_static_scene import build_case2_static_scene
    scene = build_case2_static_scene(scene_version)
    with direct_connection() as client:
        loaded = load_case2_static_scene(scene)
        state = install_nominal_assembly_state(scene, loaded)
        state.update({"scene": scene, "loaded": loaded, "client_id": client})
        yield state
