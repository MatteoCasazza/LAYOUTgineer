"""DIRECT-only static dual-robot HOME diagnostic; never task feasibility."""
import argparse
import itertools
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
from thesis.benchmarks.industrial_kitting_pybullet import load_robot
from thesis.benchmarks.case2_fanuc_proxy_pybullet import (
    temporary_derivative, self_collision_report, read_configs, digest,
)
from thesis.configs.case2_fanuc_vacuum_config import robot_config
from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG

from thesis.simulation.case2.home import POSES, CONFIGURATIONS, NUMERICAL_TOLERANCE_M, QUERY_DISTANCE_M, UR5E_STRUCTURAL_PAIR, LIMITATIONS


from thesis.simulation.case2.home import external_path


from thesis.simulation.case2.home import resolve_fanuc_inputs


def base_poses(name):
    return tuple(((x, y, .75), (0., 0., yaw)) for x, y, yaw in POSES[name])


from thesis.simulation.case2.home import body_mapping


from thesis.simulation.case2.home import physical_links


from thesis.simulation.case2.home import classify_contact


from thesis.simulation.case2.home import pair_row


from thesis.simulation.case2.home import ur5e_self_report


from thesis.simulation.case2.home import fanuc_self_report


from thesis.simulation.case2.home import load_home_robots


from thesis.simulation.case2.home import inspect_configuration


def screenshot(name, client, output, image_size):
    target = (0, 0, 1.15)
    canvas = Image.new("RGB", (2 * image_size, image_size + 65), "white")
    draw = ImageDraw.Draw(canvas)
    for column, (eye, up, label) in enumerate((((0, 0, 4.8), (0, 1, 0), "TOP"),
                                               ((3.1, -3.4, 2.9), (0, 0, 1), "ISOMETRIC"))):
        view = p.computeViewMatrix(eye, target, up)
        projection = p.computeProjectionMatrixFOV(45, 1, .05, 20)
        rgba = p.getCameraImage(image_size, image_size, viewMatrix=view, projectionMatrix=projection,
                                renderer=p.ER_TINY_RENDERER, physicsClientId=client)[2]
        frame = Image.fromarray(np.asarray(rgba, dtype=np.uint8).reshape(image_size, image_size, 4)).convert("RGB")
        canvas.paste(frame, (column * image_size, 35))
        draw.text((column * image_size + 10, 20), label, fill="black")
    draw.text((10, 3), f"{name} | UR5e-Hand-E + Fanuc vacuum proxy v1 | HOME", fill="black")
    draw.text((10, image_size + 45), "Static HOME only | not task feasibility | no dynamics / planning", fill="black")
    path = output / f"{name}.png"
    canvas.save(path)
    return path.name


def run(urdf, archive, output, names=CONFIGURATIONS, image_size=800):
    urdf, archive = resolve_fanuc_inputs(urdf, archive)
    output = Path(output).resolve()
    # Only ignored results outputs, never CAD or source locations.
    results = ROOT / "results"
    if results not in output.parents:
        raise ValueError("Diagnostic output must be inside ignored results/")
    if any(name not in CONFIGURATIONS for name in names) or not names:
        raise ValueError("Unknown or empty configuration selection")
    output.mkdir(parents=True, exist_ok=True)
    proxy, _ = read_configs()
    scene = build_case2_static_scene()
    configurations = []
    with temporary_derivative(urdf, archive) as (path, build):
        temporary_directory = path.parent
        for name in names:
            with direct_connection() as client:
                loaded = load_case2_static_scene(scene)
                robots = load_home_robots(name, path, client)
                p.performCollisionDetection(physicsClientId=client)
                result = inspect_configuration(name, scene, loaded, robots)
                result["preview"] = screenshot(name, client, output, image_size)
                configurations.append(result)
    report = {"schema": "case2_dual_robot_home_direct_v1", "scope": "Static HOME collision diagnostic only",
              "proxy_version": proxy["proxy_version"], "proxy_build": build,
              "ur5e_config": "UR5E_HANDE_KITTING_CONFIG; existing loader; gripper open",
              "ur5e_urdf_sha256": digest(ROOT / UR5E_HANDE_KITTING_CONFIG.urdf_path),
              "diagnostic_sha256": digest(__file__), "pybullet_api_version": p.getAPIVersion(),
              "numerical_tolerance_m": NUMERICAL_TOLERANCE_M, "query_distance_m": QUERY_DISTANCE_M,
              "table_mount_allowance": {"UR5e_base_link_m": .0021, "Fanuc_base_m": proxy["structural_mount_contact"]["max_penetration_m"], "contact_plane_z_m": .75},
              "limitations": LIMITATIONS, "configurations": configurations,
              "cleanup": {"temporary_directory_removed": not temporary_directory.exists(), "client_disconnected": not bool(p.isConnected(0)), "source_inputs_unchanged": True}}
    path = output / "dual_robot_home_report.json"
    path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return report


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    # Reuse the local-asset defaults of check_fanuc_vacuum_proxy.py; explicit
    # flags from the previous pre-layout CLI remain supported.
    parser.add_argument("--fanuc-urdf", type=Path, default=Path.home() / "Downloads/fanuc_crx_10ia_l.urdf")
    parser.add_argument("--fanuc-visual-zip", type=Path, default=Path.home() / "Downloads/visual.zip")
    parser.add_argument("--mode", choices=("direct",), default="direct")
    parser.add_argument("--configuration", choices=("all",) + CONFIGURATIONS, default="all")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "results/case2/dual_robot_home")
    parser.add_argument("--image-size", type=int, default=800)
    args = parser.parse_args()
    if not 256 <= args.image_size <= 2048:
        parser.error("Image size must be 256..2048")
    try:
        resolve_fanuc_inputs(args.fanuc_urdf, args.fanuc_visual_zip)
    except ValueError as error:
        parser.error(str(error))
    return args


def main():
    args = parse_args()
    names = CONFIGURATIONS if args.configuration == "all" else (args.configuration,)
    report = run(args.fanuc_urdf, args.fanuc_visual_zip, args.output_dir, names, args.image_size)
    for result in report["configurations"]:
        print(result["configuration"], json.dumps(result["summary"], sort_keys=True))
    print("Static HOME only; no task-feasible or collision-free certification.")
    print("Report:", args.output_dir / "dual_robot_home_report.json")
    print("Cleanup:", report["cleanup"])
    return 0  # Completed diagnostic even when collisions are observed.


if __name__ == "__main__":
    raise SystemExit(main())
