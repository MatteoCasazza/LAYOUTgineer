"""Pure Case 2 reference-scene adapter. Final CAD is read, never regenerated."""
import json
from pathlib import Path

import numpy as np

from thesis.benchmarks.industrial_kitting_layout import pose_spec_to_transform, transform_to_payload
from thesis.experiments.industrial_kitting_visual_input import canonical_json_bytes, sha256_bytes
from thesis.visualization.industrial_kitting_scene_renderer import _mesh_vertices

ROOT = Path(__file__).resolve().parents[3]
CAD_ROOT = ROOT / "assets/case2/electronic_control_box/v2_1_1"
PART_NAMES = tuple(f"P{i}" for i in range(8))
SOURCE_NAMES = tuple(f"source_P{i}" for i in range(1, 8))
SOURCE_XY_M = ((-.40, -.09), (-.22, -.22), (-.03, -.22),
               (.17, -.22), (.39, -.18), (.40, .015), (-.40, .18))
# Case 2 nominal table; independent of the frozen Case 1 table.
TABLE_LENGTH = 2.4
TABLE_WIDTH = 1.4
TABLE_THICKNESS = .06
TABLE_SURFACE_Z = .75
MM_TO_M = .001
SOURCE_CLEARANCE_M = .002


def translation(position):
    return pose_spec_to_transform({"position": list(position), "orientation_rpy": [0, 0, 0]})


def mesh_bounds(path, world_transform):
    """Bounds of actual binary STL vertices, with one conversion to metres."""
    vertices = _mesh_vertices(path.read_bytes()).reshape(-1, 3) * MM_TO_M
    t = np.asarray(world_transform)
    world = vertices @ t[:3, :3].T + t[:3, 3]
    return [world.min(axis=0).tolist(), world.max(axis=0).tolist()]


def box_bounds(dimensions, world_transform):
    t = np.asarray(world_transform)
    half = np.asarray(dimensions) / 2
    center = t[:3, 3]
    extent = np.abs(t[:3, :3]) @ half
    return [(center-extent).tolist(), (center+extent).tolist()]


def bounds_overlap(a, b):
    """Signed overlap per axis; <=0 on one axis proves no positive volume."""
    return np.minimum(a[1], b[1]) - np.maximum(a[0], b[0])


def build_case2_static_scene(scene_version="v1"):
    """Explicit versions: historical v1 default, shared P6 source in opt-in v2."""
    if scene_version == "v2":
        from thesis.benchmarks.case2_p6_source_fixture import build_integrated_scene_v2
        return build_integrated_scene_v2()
    if scene_version != "v1":
        raise ValueError("Unknown Case 2 scene version")
    manifest_path = CAD_ROOT / "design_manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    records = manifest["parts"]
    if (manifest["units"] != "mm" or manifest["product_revision"] != "2.1.1"
            or len(records) != 8 or {r["id"] for r in records} != set(PART_NAMES)):
        raise ValueError("Expected final V2.1.1: eight unique P0-P7 in mm")
    records = {r["id"]: r for r in records}
    cad_report_path = CAD_ROOT / "validation_report.json"
    cad_report = json.loads(cad_report_path.read_text(encoding="utf-8"))
    if cad_report["status"] != "PASS" or cad_report["generator_sha256"] != manifest["source_sha256"]:
        raise ValueError("Final static CAD reference report is stale or failed")
    validated_exports = {k.replace(chr(92), "/"): v for k,v in cad_report["export_sha256"].items()}
    table_dimensions = [TABLE_LENGTH, TABLE_WIDTH, TABLE_THICKNESS]
    table_t = translation([0, 0, TABLE_SURFACE_Z-TABLE_THICKNESS/2])
    # Fixture origin is the centre of the P0 support plane. Explicit F=A.
    fixture_t = translation([0, .16, TABLE_SURFACE_Z+.02])
    fixture_to_assembly = np.eye(4)
    assembly_t = fixture_t @ fixture_to_assembly
    frames = {"world": transform_to_payload(np.eye(4)),
              "table": transform_to_payload(table_t),
              "fixture": transform_to_payload(fixture_t),
              "assembly": transform_to_payload(assembly_t)}
    table = {"name": "table", "role": "table", "geometry": {"kind": "box", "dimensions": table_dimensions},
             "world_transform": frames["table"]}
    # One fixture body: support plate plus low external lateral stops, 0.5 mm
    # nominal lateral clearance. No clamp force/constraint or CAD modification.
    fixture_boxes = [{"name": "support_plate", "dimensions_m": [.310, .230, .020],
                      "center_fixture_m": [0, 0, -.010]}]
    for side in (-1, 1):
        for y in (-.070, .070):
            fixture_boxes.append({"name": f"x_stop_{side}_{y}", "dimensions_m": [.010, .025, .008],
                                  "center_fixture_m": [side*.1455, y, .004]})
        fixture_boxes.append({"name": f"y_stop_{side}", "dimensions_m": [.200, .010, .008],
                              "center_fixture_m": [0, side*.1055, .004]})
    fixture = {"name": "assembly_fixture", "role": "static_fixture",
               "geometry": {"kind": "fixture_compound", "boxes": fixture_boxes},
               "world_transform": frames["fixture"]}
    objects = [table, fixture]
    sources, goals = {}, {}
    hashes = {manifest_path.relative_to(ROOT).as_posix(): sha256_bytes(manifest_path.read_bytes()),
              cad_report_path.relative_to(ROOT).as_posix(): sha256_bytes(cad_report_path.read_bytes())}
    for index, pid in enumerate(PART_NAMES):
        record = records[pid]
        nominal = record["nominal_pose"]
        if nominal["maps"] != "part_local_to_assembly" or nominal["quaternion_xyzw"] != [0, 0, 0, 1]:
            raise ValueError(f"{pid}: final CAD frame/orientation contract changed")
        path = (CAD_ROOT / record["files"]["stl"]).resolve()
        if CAD_ROOT not in path.parents or not path.is_file() or path.suffix.lower() != ".stl":
            raise ValueError(f"{pid}: missing/unsafe final STL")
        relative = path.relative_to(ROOT).as_posix()
        hashes[relative] = sha256_bytes(path.read_bytes())
        if hashes[relative] != validated_exports.get(path.relative_to(CAD_ROOT).as_posix()):
            raise ValueError(f"{pid}: STL hash differs from final static CAD report")
        geometry = {"kind": "mesh", "visual_mesh": relative, "collision_mesh": relative,
                    "mesh_scale_to_m": [MM_TO_M]*3}
        goal = assembly_t @ translation(np.asarray(nominal["translation_mm"])*MM_TO_M)
        goals[pid] = transform_to_payload(goal)
        local_bounds = mesh_bounds(path, np.eye(4))
        if pid == "P0":
            if nominal["translation_mm"] != [0, 0, 0] or record.get("initial_state") != "preloaded_fixed":
                raise ValueError("P0 must be preloaded at assembly identity")
            initial = goal
        else:
            station_name = f"source_{pid}"
            xy = SOURCE_XY_M[index-1]
            source_t = translation([*xy, TABLE_SURFACE_Z])
            source_to_part = translation([0, 0, SOURCE_CLEARANCE_M-local_bounds[0][2]])
            initial = source_t @ source_to_part
            frames[station_name] = transform_to_payload(source_t)
            sources[station_name] = {
                "name": station_name, "part_id": pid, "role": "logical_source_frame",
                "world_transform": frames[station_name],
                "part_in_source_transform": transform_to_payload(source_to_part),
                "footprint_dimensions_m": (np.asarray(local_bounds[1][:2])-local_bounds[0][:2]+.02).tolist(),
                "body_id": None,
            }
        objects.append({"name": pid, "role": "preloaded_fixed" if pid == "P0" else "task_object",
                        "geometry": geometry, "world_transform": transform_to_payload(initial),
                        "local_mesh_bounds_m": local_bounds})
    scene = {"schema": "case2_static_scene_v1", "units": "m", "reference_layout": True,
             "frames": frames, "fixture_to_assembly_transform": transform_to_payload(fixture_to_assembly),
             "source_stations": sources, "physical_objects": objects, "goal_transforms": goals,
             "source_sha256": hashes,
             "cad_reference": {"status": cad_report["status"], "checked_pairs": cad_report["checked_pairs"],
                               "scope": "STEP nominal assembly only, excluding the new fixture and table"},
             "fixture_lateral_clearance_m": .0005,
             "intended_contacts": [
                 {"objects": ["table", "assembly_fixture"], "surfaces": "table top / support plate bottom",
                  "contact_plane_z_m": TABLE_SURFACE_Z},
                 {"objects": ["assembly_fixture", "P0"], "surfaces": "support plate top / P0 underside",
                  "contact_plane_z_m": TABLE_SURFACE_Z+.02}],
             "assumptions": ["P0 fixed by zero mass; fixture mechanical retention is not certified",
                             "Source stations are logical frames, 2 mm above table; no gravity support claim",
                             "Visual and collision resources are separate fields using the same final STL",
                             "All bodies mass zero; no dynamics, robot, grasp, task sequence or planning"]}
    canonical_json_bytes(scene)
    return scene


def object_bounds_components(obj, transform=None):
    """Actual mesh bounds or individual fixture-box bounds in world metres."""
    t = np.asarray(obj["world_transform"] if transform is None else transform)
    geometry = obj["geometry"]
    if geometry["kind"] == "mesh" and obj.get("bounds_partition") == "triangle_underside_key":
        # Conservative partition of EVERY actual triangle, not a collision proxy.
        # Retains the empty space beside P6's underside key, unlike one AABB.
        triangles = _mesh_vertices((ROOT/geometry["collision_mesh"]).read_bytes()).reshape(-1,3,3)*MM_TO_M
        mask = np.any(triangles[:,:,2] < 0, axis=1)
        bounds = []
        for subset in (triangles[mask], triangles[~mask]):
            if not len(subset):
                continue
            vertices = subset.reshape(-1,3) @ t[:3,:3].T+t[:3,3]
            bounds.append([vertices.min(axis=0).tolist(), vertices.max(axis=0).tolist()])
        return bounds
    if geometry["kind"] == "mesh":
        return [mesh_bounds(ROOT/geometry["collision_mesh"], t)]
    if geometry["kind"] == "box":
        return [box_bounds(geometry["dimensions"], t)]
    return [box_bounds(b["dimensions_m"], t @ translation(b["center_fixture_m"]))
            for b in geometry["boxes"]]
