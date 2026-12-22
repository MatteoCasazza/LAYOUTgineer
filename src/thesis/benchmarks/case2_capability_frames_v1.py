"""Offline local task-frame extraction. No backend imports or world XY examples."""
import ast
import copy
import hashlib
import json
from functools import lru_cache
from pathlib import Path
import numpy as np
from thesis.benchmarks.case2_static_scene import ROOT, CAD_ROOT, build_case2_static_scene
from thesis.benchmarks.case2_task_frames import resolve_task_frames, SPEC_PATH, SPEC_V2_PATH

BASE_HELPER = ROOT / "src/thesis/simulation/case2/home.py"
P6 = ROOT / "src/thesis/benchmarks/case2_p6_source_fixture.py"

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def inputs():
    paths = [Path(__file__), BASE_HELPER, P6, SPEC_PATH, SPEC_V2_PATH,
             CAD_ROOT / "design_manifest.json", CAD_ROOT / "validation_report.json",
             ROOT / "src/thesis/benchmarks/case2_static_scene.py",
             ROOT / "src/thesis/benchmarks/case2_task_frames.py"]
    paths += list((ROOT/"src/thesis/simulation").rglob("*.py"))
    paths += [ROOT/"src/thesis/benchmarks/industrial_kitting_pybullet.py"]
    return {p.relative_to(ROOT).as_posix(): sha(p) for p in paths}

def base_z():
    # Read the actual constant used by the scene loader, without importing it.
    fn = next(n for n in ast.parse(BASE_HELPER.read_text()).body
              if isinstance(n, ast.FunctionDef) and n.name == "base_poses")
    return float(ast.literal_eval(fn.body[0].value.args[0].elt.elts[0].elts[2]))

@lru_cache(maxsize=4)
def _local_frames(input_key):
    scene = build_case2_static_scene("v1")
    overlay = json.loads(SPEC_V2_PATH.read_bytes())
    if ((ROOT/overlay["base_spec"]).resolve() != SPEC_PATH.resolve() or overlay["scene_version"] != "v2"
        or overlay["changed_nominal_waypoints"] != {"P6": ["pre_grasp", "grasp", "retreat_pick"]}):
        raise ValueError("capability_frame_overlay_changed")
    tree = ast.parse(P6.read_text())
    rise = next(ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign)
                and any(isinstance(t, ast.Name) and t.id == "RAISE_M" for t in n.targets))
    scene["source_stations"]["source_P6"]["part_in_source_transform"][2][3] += rise
    spec = json.loads(SPEC_PATH.read_bytes())
    tasks = resolve_task_frames(scene, json.loads((CAD_ROOT / "design_manifest.json").read_bytes()), spec)
    rows = []
    for task in tasks["tasks"]:
        source = scene["source_stations"][task["source_frame"]]
        waypoints = {}
        for name, waypoint in task["waypoints"].items():
            pick = name in ("pre_grasp", "grasp", "retreat_pick")
            parent = source["world_transform"] if pick else scene["frames"]["fixture"]
            waypoints[name] = {"parent_frame": task["source_frame"] if pick else "assembly_fixture",
                "T_parent_TCP": (np.linalg.inv(parent) @ waypoint["world_transform"]).tolist(),
                **{k: waypoint[k] for k in ("tool_state_before", "tool_state_after", "carrying_after", "event")}}
        rows.append({"task": task["part"], "robot": task["robot"], "tcp_link": task["tcp_link"],
            "predecessors": task["task_predecessors"], "waypoints": waypoints,
            "T_part_TCP": task["grasp_transform_part_tcp"],
            "insertion_axis_fixture": task["insertion_axis_assembly"]})
    return {"version": "case2_local_capability_frames_v1", "units": "m/rad",
        "frame_Z_m": {"robot_base": base_z(), "sources": {k: v["world_transform"][2][3]
            for k, v in scene["source_stations"].items()}, "assembly_fixture": scene["frames"]["fixture"][2][3]},
        "tasks": rows, "input_sha256": dict(input_key)}

def local_frames():
    return copy.deepcopy(_local_frames(tuple(sorted(inputs().items()))))

def planar_frame(pose, z):
    import math
    if set(pose) != {"x", "y", "yaw"} or not all(np.isfinite(v) for v in pose.values()):
        raise ValueError("finite_XY_yaw_required")
    c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
    return np.array([[c,-s,0,pose["x"]],[s,c,0,pose["y"]],[0,0,1,z],[0,0,0,1.]])
