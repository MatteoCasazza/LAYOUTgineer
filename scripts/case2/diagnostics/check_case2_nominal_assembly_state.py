"""DIRECT check of manifest nominal assembly poses; not a collision certificate."""
import argparse
import itertools
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))

import numpy as np
import pybullet as p
from thesis.benchmarks.case2_static_scene import CAD_ROOT, PART_NAMES
from thesis.benchmarks.case2_static_pybullet import (
    nominal_assembly_state, diagnose_snapshot, provenance, NUMERICAL_LENGTH_TOLERANCE_M,
)
from thesis.experiments.industrial_kitting_visual_input import sha256_bytes


def classify_distance(distance):
    if distance is None:
        return "no_points_returned; not a collision-free result"
    if distance < -NUMERICAL_LENGTH_TOLERANCE_M:
        return "negative_backend_distance; diagnostic only, not CAD volume evidence"
    if abs(distance) <= NUMERICAL_LENGTH_TOLERANCE_M:
        return "backend_contact_within_numerical_precision"
    return "positive_backend_distance"


def inspect_nominal_assembly_state(state):
    scene, loaded = state["scene"], state["loaded"]
    names = [obj["name"] for obj in scene["physical_objects"]]
    ids = loaded["object_ids"]
    all_ids = [p.getBodyUniqueId(i) for i in range(p.getNumBodies())]
    if (list(ids) != names or len(set(ids.values())) != len(names) or set(ids.values()) != set(all_ids)
            or sum(o["name"] == "P0" for o in scene["physical_objects"]) != 1
            or any(s["part_id"] == "P0" for s in scene["source_stations"].values())):
        description = "ten unique scene bodies" if scene.get("scene_version","v1") == "v1" else "twelve unique scene bodies"
        raise RuntimeError(f"Expected {description}, with P0 only in assembly")
    if state["p0_pose_before"] != state["p0_pose_after"]:
        raise RuntimeError("P0 moved during nominal installation")
    comparisons = state["pose_comparison"]
    for name, record in comparisons.items():
        expected, actual = record["expected_world_pose"], record["actual_world_pose"]
        position_error = float(np.max(np.abs(np.asarray(expected["position_m"])-actual["position_m"])))
        e, a = np.asarray(expected["quaternion_xyzw"]), np.asarray(actual["quaternion_xyzw"])
        quaternion_error = float(min(np.max(np.abs(e-a)), np.max(np.abs(e+a))))
        record["position_max_abs_error_m"] = position_error
        record["quaternion_max_abs_error"] = quaternion_error
        if position_error > 1e-9 or quaternion_error > 1e-9:
            raise RuntimeError(f"{name}: nominal world pose mismatch")
        if record["mass"] != 0 or any(v != 0 for v in record["linear_velocity_m_s"]+record["angular_velocity_rad_s"]):
            raise RuntimeError(f"{name}: non-static state")
    geometry = diagnose_snapshot(scene, loaded)
    p0_bounds = np.asarray(geometry["bodies"]["P0"]["geometric_bounds_m"])
    containment = {}
    for pid in PART_NAMES[1:]:
        bounds = np.asarray(geometry["bodies"][pid]["geometric_bounds_m"])
        inside = bool(np.all(bounds[0,:2] >= p0_bounds[0,:2]-1e-9) and
                      np.all(bounds[1,:2] <= p0_bounds[1,:2]+1e-9))
        containment[pid] = {"inside_p0_xy": inside, "geometric_bounds_m": bounds.tolist()}
        if not inside:
            raise RuntimeError(f"{pid}: outside P0 XY envelope")
    contact_reports = []
    for pair in geometry["pair_checks"]:
        a,b = pair["objects"]
        contacts = p.getContactPoints(ids[a], ids[b])
        contact_reports.append({
            "objects": [a,b], "concave_cad_pair": a in PART_NAMES and b in PART_NAMES,
            "closest_point_count": pair["closest_point_count"],
            "minimum_backend_distance_m": pair["minimum_backend_distance_m"],
            "distance_classification": classify_distance(pair["minimum_backend_distance_m"]),
            "contacts": [{"link_a": int(c[3]), "link_b": int(c[4]),
                          "position_on_a_m": list(c[5]), "position_on_b_m": list(c[6]),
                          "normal_on_b": list(c[7]), "backend_distance_m": float(c[8]),
                          "classification": classify_distance(float(c[8]))} for c in contacts],
            "policy": "Reported only; no contact-derived failure or concave CAD collision-free claim",
        })
    authorities = {}
    for name in ("validation_report.json", "vertical_assembly_sweep_report.json"):
        path = CAD_ROOT / name
        report = json.loads(path.read_text(encoding="utf-8"))
        authorities[name] = {"path": path.relative_to(ROOT).as_posix(), "status": report["status"],
                             "sha256": sha256_bytes(path.read_bytes()),
                             "scope": "Independent static CAD / sampled sweep, not PyBullet contacts"}
    return {"schema": "case2_nominal_assembly_state_v1", "status": "PASS_NOMINAL_ASSEMBLY_STATE",
            "scene_version":scene.get("scene_version","v1"), "units": "m", "snapshot": "assembled", "body_count": len(all_ids),
            "p0_unique": True, "p0_unchanged": True, "p0_pose_before": state["p0_pose_before"],
            "p0_pose_after": state["p0_pose_after"], "p7_installed": True,
            "pose_comparison": comparisons, "frame_world_transforms": scene["frames"],
            "fixture_to_assembly_transform": scene["fixture_to_assembly_transform"],
            "xy_containment": containment, "geometry_diagnostics": geometry,
            "backend_contact_diagnostics": contact_reports, "resources": loaded["resources"],
            "simulation": {"mode": "DIRECT", "stepSimulation_called": False,
                           "gravity_integration": False, "all_masses_zero": True, "all_velocities_zero": True},
            "pose_position_tolerance_m": 1e-9, "pose_quaternion_tolerance": 1e-9,
            "collision_claim": "No PyBullet collision-free claim; concave CAD geometry authority remains committed CAD validation and vertical sweep",
            "cad_authorities": authorities, "provenance": provenance(scene)}


def run_diagnostic(report_path=None, scene_version="v1"):
    path = None if report_path is None else Path(report_path).resolve()
    if path is not None and (not path.is_relative_to(ROOT/"results/case2") or path.suffix.lower() != ".json"):
        raise ValueError("Report must be a JSON under ignored results/case2")
    with nominal_assembly_state(scene_version) as state:
        report = inspect_nominal_assembly_state(state)
    # Write only after guaranteed disconnection, outside immutable CAD assets.
    if path is not None:
        path.parent.mkdir(parents=True,exist_ok=True)
        path.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report",type=Path,default=ROOT/"results/case2/nominal_assembly_state_report.json")
    parser.add_argument("--scene-version",choices=("v1","v2"),default="v1")
    args = parser.parse_args()
    try:
        report = run_diagnostic(args.report,args.scene_version)
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}",file=sys.stderr)
        sys.exit(1)
    print(report["status"])
    print("P0 unique and unchanged; P1-P7 at manifest nominal world poses; P7 installed")
    print("Scene",report["scene_version"],"| bodies:",report["body_count"],"| zero velocities; finite metre AABBs; P1-P7 inside P0 XY")
    print("Contact diagnostics only; no PyBullet concave-pair collision-free claim")
    print("DIRECT; no stepSimulation, dynamics, robot, grasp or planning")
    print(f"Report: {args.report}")
