"""DIRECT visualization of proposed task frames; no robots or collision queries."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw
import pybullet as p

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))
from thesis.benchmarks.case2_static_scene import build_case2_static_scene
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
from thesis.benchmarks.case2_task_frames import materialize_task_frames, validate_task_eligibility, SPEC_PATH, SPEC_V2_PATH
from thesis.experiments.industrial_kitting_visual_input import sha256_bytes


def capture_frames(report, subset, view_name, client):
    width, height = 800, 900
    canvas_width = 1200
    target = [0, 0, .83]
    if subset == "assembly":
        target = [0, .16, .85]
    eye, up = ([0, 0, 2.35], [0, 1, 0]) if view_name == "top" else ([1.05, -1.35, 1.65], [0, 0, 1])
    if subset == "assembly":
        eye = [0, .16, 1.65] if view_name == "top" else [.6, -.45, 1.4]
    view = p.computeViewMatrix(eye, target, up)
    projection = p.computeProjectionMatrixFOV(48, width/height, .02, 8)
    pixels = p.getCameraImage(width, height, viewMatrix=view, projectionMatrix=projection,
                              renderer=p.ER_TINY_RENDERER, physicsClientId=client)[2]
    frame = Image.fromarray(np.asarray(pixels, dtype=np.uint8).reshape(height, width, 4)).convert("RGB")
    image = Image.new("RGB", (canvas_width, height), "white")
    image.paste(frame, (0, 0))
    draw = ImageDraw.Draw(image)
    vp = np.asarray(projection).reshape(4, 4, order="F") @ np.asarray(view).reshape(4, 4, order="F")
    def project(point):
        clip = vp @ [*point, 1]
        ndc = clip[:2] / clip[3]
        return tuple(((ndc + [1, -1]) * [width/2, -height/2]).tolist())
    phases = ("pre_grasp", "grasp", "retreat_pick") if subset == "source" else ("pre_place", "place", "retreat_place")
    short = {"pre_grasp": "PRE", "grasp": "G", "retreat_pick": "OUT", "pre_place": "PRE", "place": "PLACE", "retreat_place": "OUT"}
    row_number = 0
    for task in report["tasks"]:
        groups = {}
        for name in phases:
            transform = np.asarray(task["waypoints"][name]["world_transform"])
            # Identical pre-place / retreat origins share a marker and both labels.
            key = tuple(transform[:3, 3])
            groups.setdefault(key, {"transform": transform, "names": []})["names"].append(name)
        for index, group in enumerate(groups.values()):
            transform = group["transform"]
            start = project(transform[:3, 3])
            for axis, color in zip(range(3), ((220, 35, 35), (25, 155, 35), (30, 60, 225))):
                end = project(transform[:3, 3] + .025 * transform[:3, axis])
                draw.line([start, end], fill=color, width=2)
            x, y = start
            draw.ellipse([x-3, y-3, x+3, y+3], fill=(20, 20, 20))
            row_number += 1
            text = task["part"] + " " + "/".join(short[n] for n in group["names"])
            # A numbered key avoids unreadable overlapping labels at the fixture.
            draw.text((x+4, y-8), str(row_number), fill=(10, 10, 10), stroke_width=1, stroke_fill="white")
            row_y = 70 + (row_number-1) * 34
            draw.text((width+10, row_y), f"{row_number}: {text}", fill="black")
            xyz = transform[:3, 3]
            draw.text((width+10, row_y+14), "XYZ m: " + ", ".join(f"{v:.4f}" for v in xyz), fill=(60, 60, 60))
        low = np.asarray(task["waypoints"][phases[1]]["world_transform"])[:3, 3]
        high = np.asarray(task["waypoints"][phases[0]]["world_transform"])[:3, 3]
        draw.line([project(low), project(high)], fill=(100, 100, 100), width=1)
    draw.rectangle([0, 0, canvas_width, 48], fill="white")
    draw.text((10, 8), f"Case 2 task TCP frames | {subset} | {view_name} | X red, Y green, Z blue", fill="black")
    draw.text((10, 27), "Source snapshot; assembly markers are nominal goals. Proposed grasps; no robot/IK/collision/motion validation.", fill="black")
    return image


def run_diagnostic(output_dir=None, spec_version="v1"):
    output = Path(output_dir).resolve() if output_dir is not None else None
    if output is not None and not output.is_relative_to(ROOT / "results/case2"):
        raise ValueError("Outputs must remain under ignored results/case2")
    if spec_version not in ("v1","v2"): raise ValueError("Unknown task spec version")
    scene = build_case2_static_scene(spec_version)
    report = materialize_task_frames(scene, SPEC_V2_PATH if spec_version == "v2" else SPEC_PATH)
    report["scene_version"] = spec_version
    report["task_spec_version"] = spec_version
    for task in report["tasks"]:
        # Check the emitted metadata as well as the source specification.
        profiles = {"nominal": {"robot": task["robot"]},
                    "other": {"robot": "UR5e" if task["robot"] == "Fanuc" else "Fanuc"}}
        validate_task_eligibility({**task, "tool_profile": "nominal"}, profiles)
    report["images"] = {}
    with direct_connection() as client:
        loaded = load_case2_static_scene(scene)
        report["resources"] = loaded["resources"]
        report["body_count"] = p.getNumBodies(physicsClientId=client)
        if output is not None:
            output.mkdir(parents=True, exist_ok=True)
            for subset in ("source", "assembly"):
                for view in ("top", "isometric"):
                    name = f"{subset}_{view}.png"
                    image = capture_frames(report, subset, view, client)
                    image.save(output / name)
                    report["images"][name] = {"sha256": sha256_bytes((output / name).read_bytes()), "size_px": list(image.size)}
    report["cleanup"] = {"client_disconnected": not bool(p.isConnected(client))}
    report["diagnostic_scope"] = "Only static scene loaded; frame overlays are not physical bodies. No robot, tool, attachment, collision queries or simulation stepping."
    if output is not None:
        (output / "task_frames_report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "results/case2/task_frames")
    parser.add_argument("--spec-version",choices=("v1","v2"),default="v1")
    args = parser.parse_args()
    report = run_diagnostic(args.output_dir,args.spec_version)
    print(report["status"], "| task spec",report["task_spec_version"],"| scene",report["scene_version"],"| 7 tasks, 42 world TCP frames | bodies:",report["body_count"])
    for task in report["tasks"]:
        grasp = np.asarray(task["waypoints"]["grasp"]["world_transform"])[:3, 3]
        place = np.asarray(task["waypoints"]["place"]["world_transform"])[:3, 3]
        print(task["part"], task["robot"], task["tcp_link"], "source grasp [m]", grasp.tolist(),
              "place [m]", place.tolist(), "predecessors", task["predecessors"],
              "nominal_assignment", task["nominal_assignment"],
              "validated_eligible_robots", task["validated_eligible_robots"],
              "cross_tool", task["cross_tool_eligibility_status"],
              "eligibility_by_robot", task["eligibility_status_by_robot"])
    print("Proposed/unvalidated grasps, especially P3/P6; no reachability or motion feasibility claim.")
    print("Report:", args.output_dir / "task_frames_report.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
