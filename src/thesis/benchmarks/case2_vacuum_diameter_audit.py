"""Read-only diameter audit: analytic clearances on declared/STEP planar faces.

Requires existing CadQuery for terminal STEP inspection. No CAD generation,
Bullet, proxy modification, IK, force or dynamics.
"""
import json
import math
from pathlib import Path

from thesis.benchmarks.case2_task_frames import materialize_task_frames, ROOT, SPEC_PATH
from thesis.experiments.industrial_kitting_visual_input import sha256_bytes

TOOL_PATH = ROOT / "assets/case2/fanuc_proxy/v1/fanuc_vacuum_tool_v1.json"


def disk_clearances(center_uv, rectangle, radius, holes=()):
    """Continuous disk, not rim sampling; signed analytic distances in mm."""
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError("Expected finite positive radius")
    u, v = center_uv
    lo_u, hi_u, lo_v, hi_v = rectangle
    if not all(math.isfinite(x) for x in (*center_uv, *rectangle)) or lo_u >= hi_u or lo_v >= hi_v:
        raise ValueError("Invalid rectangle/center")
    margins = {"negative_u": u-radius-lo_u, "positive_u": hi_u-u-radius,
               "negative_v": v-radius-lo_v, "positive_v": hi_v-v-radius}
    circular = [{"center_uv_mm": [x, y], "radius_mm": r,
                 "radial_clearance_mm": math.hypot(u-x, v-y)-r-radius} for x, y, r in holes]
    minimum = min([*margins.values(), *(h["radial_clearance_mm"] for h in circular)])
    return {"disk_radius_mm": radius, "center_uv_mm": list(center_uv), "rectangle_uv_mm": list(rectangle),
            "edge_clearance_mm": margins, "hole_clearance_mm": circular,
            "minimum_radial_clearance_mm": minimum,
            "geometrically_compatible": minimum >= 0.}


def top_disk_impossibility_bound(rectangle, holes, radius):
    """Analytic coverage bound for collinear holes, without grid/epsilon.

    Every disk center fitting the rectangle is within sqrt(dx^2+dy^2) of
    some hole center. A negative resulting gap proves unavoidable overlap.
    """
    lo, hi, bottom, top = rectangle
    allowed = [lo+radius, hi-radius, bottom+radius, top-radius]
    if allowed[0] > allowed[1] or allowed[2] > allowed[3]:
        return {"no_feasible_center": True, "reason": "Disk wider than outer rectangle"}
    if not holes or len({h[1] for h in holes}) != 1:
        return {"no_feasible_center": None, "reason": "Collinear-hole proof not applicable"}
    xs = sorted(h[0] for h in holes)
    critical = [allowed[0], allowed[1]] + [(a+b)/2 for a, b in zip(xs, xs[1:]) if allowed[0] <= (a+b)/2 <= allowed[1]]
    dx = max(min(abs(x-hx) for hx in xs) for x in critical)
    dy = max(abs(allowed[2]-holes[0][1]), abs(allowed[3]-holes[0][1]))
    gap_upper_bound = math.hypot(dx, dy)-min(h[2] for h in holes)-radius
    return {"allowed_center_rectangle_mm": allowed, "nearest_hole_center_distance_upper_bound_mm": math.hypot(dx, dy),
            "best_possible_hole_gap_upper_bound_mm": gap_upper_bound,
            "no_feasible_center": gap_upper_bound < 0.,
            "reason": "Every outer-fitting center necessarily overlaps a hole" if gap_upper_bound < 0 else "Bound does not exclude a feasible center"}


def planar_face(face, axes):
    vertices = [v.toTuple() for v in face.outerWire().Vertices()]
    bounds = [min(v[axes[0]] for v in vertices), max(v[axes[0]] for v in vertices),
              min(v[axes[1]] for v in vertices), max(v[axes[1]] for v in vertices)]
    # Audit only proven axis-aligned rectangular outer wires and circular voids.
    expected_corners = {(u, v) for u in bounds[:2] for v in bounds[2:]}
    if len(face.outerWire().Edges()) != 4 or any(e.geomType() != "LINE" for e in face.outerWire().Edges()) or {(v[axes[0]], v[axes[1]]) for v in vertices} != expected_corners:
        raise ValueError("Unsupported non-rectangular face")
    holes = []
    for wire in face.innerWires():
        edges = wire.Edges()
        if len(edges) != 1 or edges[0].geomType() != "CIRCLE":
            raise ValueError("Unsupported non-circular inner boundary")
        edge = edges[0]
        center = edge.arcCenter().toTuple()  # Analytic center, not sampled centroid.
        holes.append((center[axes[0]], center[axes[1]], edge.radius()))
    return bounds, sorted(holes)


def terminal_surfaces(step_path, radius):
    import cadquery as cq
    solid = cq.importers.importStep(str(step_path)).val()
    planes = [f for f in solid.Faces() if f.geomType() == "PLANE"]
    up_faces = [f for f in planes if f.normalAt().toTuple() == (0., 0., 1.)]
    top = max(up_faces, key=lambda f: f.Center().z)
    rect, holes = planar_face(top, (0, 1))
    center = [(rect[0]+rect[1])/2, (rect[2]+rect[3])/2]
    top_result = {"surface": "STEP top plane with actual circular access voids; not a declared vacuum region",
                  "candidate_center_part_mm": [*center, top.Center().z],
                  "clearances": disk_clearances(center, rect, radius, holes),
                  "any_center_proof": top_disk_impossibility_bound(rect, holes, radius)}
    sides = []
    for sign in (-1., 1.):
        face = max((f for f in planes if f.normalAt().toTuple() == (sign, 0., 0.)), key=lambda f: sign*f.Center().x)
        rect, holes = planar_face(face, (1, 2))
        center = [(rect[0]+rect[1])/2, (rect[2]+rect[3])/2]
        sides.append({"surface": "Natural lateral terminal face used for Hand-E; STEP rectangle in local YZ",
                      "normal_part": [sign, 0., 0.], "candidate_center_part_mm": [face.Center().x, *center],
                      "candidate_only_not_task_tcp": True, "clearances": disk_clearances(center, rect, radius, holes)})
    return {"top": top_result, "natural_sides": sides}


def run_audit(diameter_mm=12.):
    if not math.isfinite(diameter_mm) or diameter_mm <= 0:
        raise ValueError("Expected finite positive diameter")
    tool = json.loads(TOOL_PATH.read_text())
    frames = materialize_task_frames()
    manifest_path = ROOT / frames["manifest_path"]
    manifest = json.loads(manifest_path.read_text())
    records = {p["id"]: p for p in manifest["parts"]}
    cad_report_path = manifest_path.parent / "validation_report.json"
    exports = json.loads(cad_report_path.read_text())["export_sha256"]
    exports = {k.replace(chr(92), "/"): v for k, v in exports.items()}
    paths = [SPEC_PATH, TOOL_PATH, manifest_path, cad_report_path, Path(__file__)]
    input_hashes = {p.relative_to(ROOT).as_posix(): sha256_bytes(p.read_bytes()) for p in paths}
    results = []
    radius = diameter_mm / 2
    for task in frames["tasks"]:
        record = records[task["part"]]
        row = {"part": task["part"], "volume_mm3": record["volume_mm3"],
               "mass_max_kg": None, "mass_status": "not_evaluated: no material density/range or physical mass available; CAD volume alone gives no finite maximum mass",
               "vacuum_holding_payload": "unvalidated", "dynamic_contact": "unvalidated",
               "cross_tool_eligibility": "unvalidated; no task eligibility or nominal assignment changed"}
        if "natural_flat_region_local_mm" in record:
            region = record["natural_flat_region_local_mm"]
            center = [task["grasp_transform_part_tcp"][0][3]*1000, task["grasp_transform_part_tcp"][1][3]*1000]
            row["surface_source"] = "Existing manifest natural_flat_region_local_mm and task-spec-derived nominal vacuum grasp"
            row["geometry"] = disk_clearances(center, region[:4], radius)
            row["current_tool_reference_geometry"] = disk_clearances(center, region[:4], tool["cup_diameter_m"]*500)
            row["existing_nominal_grasp_compatible"] = row["geometry"]["geometrically_compatible"]
        else:
            path = manifest_path.parent / record["files"]["step"]
            digest = sha256_bytes(path.read_bytes())
            if digest != exports[record["files"]["step"].replace(chr(92), "/")]:
                raise ValueError("Terminal STEP differs from CAD validation report")
            input_hashes[path.relative_to(ROOT).as_posix()] = digest
            row["surface_source"] = "No declared vacuum flat region; natural lateral grasp faces and top openings inspected from final STEP"
            row["terminal_surfaces"] = terminal_surfaces(path, radius)
            row["existing_nominal_grasp_compatible"] = False
            row["existing_grasp_note"] = "Existing nominal TCP belongs to lateral Hand-E grasp, not a Fanuc vacuum contact frame"
            row["potential_lateral_surface_compatibility"] = all(s["clearances"]["geometrically_compatible"] for s in row["terminal_surfaces"]["natural_sides"])
        results.append(row)
    return {"schema": "case2_vacuum_diameter_audit_v1", "candidate_diameter_mm": diameter_mm,
            "current_tool_version": tool["tool_version"], "current_diameter_mm": tool["cup_diameter_m"]*1000,
            "diameter_is_offline_candidate_only": True, "task_results": results,
            "conclusion": "Compare per-surface signed margins. Terminal top faces have access voids; lateral candidates require different contact frames/approach and tool-clearance validation. Surface fit does not establish a drop-in replacement for all existing task frames.",
            "numerical_policy": "Analytic continuous disk-to-line/circle distances in CAD mm, no epsilon, no rounding or sampled rim. Native STEP/B-rep floating arithmetic is not exact arithmetic.",
            "limits": ["Geometric surface compatibility only, not full tool/mount clearance, seal, force, payload or physical grasp validation.",
                       "No material density/range is specified for these parts; maximum mass and vacuum holding capacity are not evaluated.",
                       "No dynamic contact, stability, motion feasibility, reachability, IK, planning or robot-cell integration.",
                       "Terminal side candidates use natural face centers, not new task frames; nominal assignments and cross-tool eligibility remain unchanged."],
            "input_sha256": input_hashes}
