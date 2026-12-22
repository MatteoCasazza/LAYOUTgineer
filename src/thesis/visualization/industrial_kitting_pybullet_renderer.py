"""Fixed Case 1 reference scene: DIRECT/TinyRenderer, no evaluation or simulation.

The existing loader addresses client 0 implicitly. Run in an otherwise empty
PyBullet process; refuse an occupied client 0 rather than mutate another scene.
Logical stations are raster overlays, never added physical geometry.
"""
from __future__ import annotations

import copy
import importlib.metadata
import io
import platform
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import PIL
from PIL import Image, ImageDraw
import pybullet as p

from thesis.benchmarks.industrial_kitting_pybullet import load_industrial_kitting_scene
from thesis.benchmarks.industrial_kitting_task import build_industrial_kitting_benchmark_definition
from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG
from thesis.experiments.industrial_kitting_visual_input import (
    ROOT, REFERENCE_POSES, build_scene_context_descriptor, canonical_json_bytes,
    sha256_bytes,
)

RENDER_VERSION = "case1_pybullet_reference_v1"
REFERENCE_LAYOUT_ID = "case1_nominal_reference_v1"
REFERENCE_NOTICE = "Reference configuration only; not evaluated or optimal; all five resource poses remain decision variables."


def fixed_render_config():
    return {
        "connection": "DIRECT", "renderer": "ER_TINY_RENDERER",
        "width_px": 1200, "height_px": 900,
        "camera": {"projection": "perspective", "eye_m": [1.25, -1.7, 2.1],
                   "target_m": [0.0, 0.0, 1.0], "up": [0.0, 0.0, 1.0],
                   "fov_deg": 48.0, "near_m": 0.05, "far_m": 5.0},
        "lighting": {"lightDirection": [-1.0, -2.0, 3.0],
                     "lightColor": [1.0, 1.0, 1.0], "lightDistance": 3.0,
                     "lightAmbientCoeff": 0.6, "lightDiffuseCoeff": 0.4,
                     "lightSpecularCoeff": 0.0, "shadow": 0},
        "background_rgb": [255, 255, 255],
        "background_method": "replace segmentation background (-1) pixels",
        "segmentation_flags": "ER_SEGMENTATION_MASK_OBJECT_AND_LINKINDEX",
        "png": {"mode": "RGB", "compress_level": 9, "optimize": False},
        "station_overlay": {"representation": "logical footprint, not physical body",
                            "z_m": 0.751, "dash_count_per_edge": 12,
                            "line_width_px": 2,
                            "colors_rgb": [[0, 114, 178], [0, 158, 115], [213, 94, 0]]},
        "text_overlay": {"font": "Pillow.ImageFont.load_default()", "position_px": [12, 12],
                         "color_rgb": [32, 32, 32], "background_rgb": [255, 255, 255]},
    }


def _reference_scene(benchmark, descriptor):
    # Only extract existing geometry/poses. Do not call the scene builder's
    # domain validator or copy its tray/mesh construction algorithms.
    table = descriptor["table"]
    objects = [{"name": "table", "role": "table",
                "geometry": {"kind": "box", "dimensions": table["dimensions"]},
                "position": table["position"], "orientation_rpy": [0.0, 0.0, 0.0]}]
    objects.append({"name": "tray", "role": benchmark["resources"]["tray"]["kind"],
                    "geometry": benchmark["resources"]["tray"]["geometry"],
                    "world_transform": descriptor["resources"]["tray"]["world_transform"]})
    for name, component in descriptor["components"].items():
        objects.append({"name": name, "role": "task_object",
                        "geometry": benchmark["components"][name]["geometry"],
                        "world_transform": component["source_world_transform"]})
    return {"physical_objects": objects,
            "robot": {"name": "robot", "model": benchmark["resources"]["robot"]["model"],
                      "world_transform": descriptor["resources"]["robot"]["world_transform"]}}


def _asset_record(path):
    path = path.resolve()
    return {"path": path.relative_to(ROOT).as_posix(), "sha256": sha256_bytes(path.read_bytes())}


def _visual_resources(scene, descriptor):
    urdf = ROOT / UR5E_HANDE_KITTING_CONFIG.urdf_path
    meshes = sorted({(urdf.parent / mesh.attrib["filename"]).resolve()
                     for mesh in ET.parse(urdf).findall(".//visual/geometry/mesh")})
    resources = [{"name": "robot", "model": "UR5e_HandE", "urdf": _asset_record(urdf),
                  "visual_assets": [_asset_record(path) for path in meshes],
                  "world_transform": scene["robot"]["world_transform"]}]
    for obj in scene["physical_objects"]:
        record = copy.deepcopy(obj)
        if obj["geometry"]["kind"] == "mesh":
            record["visual_asset"] = _asset_record(ROOT / obj["geometry"]["visual_mesh"])
        resources.append(record)
    for name in ("station_A", "station_B", "station_C"):
        resources.append({"name": name, **copy.deepcopy(descriptor["resources"][name]),
                          "display": "raster overlay only"})
    return resources


def _draw_overlays(image, descriptor, cfg, view, projection):
    matrix = np.asarray(projection).reshape(4, 4, order="F") @ np.asarray(view).reshape(4, 4, order="F")
    def project(xyz):
        clip = matrix @ np.array([*xyz, 1.0])
        ndc = clip[:2] / clip[3]
        return ((ndc + [1.0, -1.0]) * [image.width / 2, -image.height / 2]).tolist()
    draw = ImageDraw.Draw(image)
    overlay = cfg["station_overlay"]
    for name, color in zip(("station_A", "station_B", "station_C"), overlay["colors_rgb"]):
        station = descriptor["resources"][name]
        dx, dy = station["dimensions_m"][:2]
        transform = np.asarray(station["world_transform"])
        corners = []
        for x, y in ((-dx/2, -dy/2), (dx/2, -dy/2), (dx/2, dy/2), (-dx/2, dy/2)):
            world = transform @ [x, y, 0.0, 1.0]
            world[2] = overlay["z_m"]
            corners.append(np.asarray(project(world[:3])))
        for start, end in zip(corners, corners[1:] + corners[:1]):
            for i in range(overlay["dash_count_per_edge"]):
                a = start + (end-start) * i / overlay["dash_count_per_edge"]
                b = start + (end-start) * (i+0.5) / overlay["dash_count_per_edge"]
                draw.line([tuple(a), tuple(b)], fill=tuple(color), width=overlay["line_width_px"])
        draw.text(tuple(corners[3] + [0, -12]), name, fill=tuple(color))
    text = "Case 1 | UR5e + Hand-E | HOME, gripper open\n" + REFERENCE_NOTICE + "\nDashed stations: logical frames (raster overlays). No simulation or feasibility inference."
    draw.rectangle([0, 0, image.width, 56], fill=tuple(cfg["text_overlay"]["background_rgb"]))
    draw.text(tuple(cfg["text_overlay"]["position_px"]), text,
              fill=tuple(cfg["text_overlay"]["color_rgb"]))


def render_pybullet_context_png():
    """Return (RGB PNG bytes, versioned JSON manifest) for one fixed reference.

    No runtime VLM integration. Requires repository working directory for the
    unchanged loader's relative URDF path. Disconnect even if loading fails.
    """
    if Path.cwd().resolve() != ROOT:
        raise ValueError("Run from the repository root (existing loader uses relative URDF paths).")
    if p.isConnected(0):
        raise RuntimeError("PyBullet client 0 is occupied; use an isolated process.")
    benchmark = build_industrial_kitting_benchmark_definition()
    descriptor = build_scene_context_descriptor(benchmark)
    scene = _reference_scene(benchmark, descriptor)
    resources = _visual_resources(scene, descriptor)
    cfg = fixed_render_config()
    camera = cfg["camera"]
    view = p.computeViewMatrix(camera["eye_m"], camera["target_m"], camera["up"])
    projection = p.computeProjectionMatrixFOV(camera["fov_deg"], cfg["width_px"]/cfg["height_px"],
                                            camera["near_m"], camera["far_m"])
    client = p.connect(p.DIRECT)
    if client < 0:
        raise RuntimeError("Could not connect PyBullet DIRECT.")
    try:
        if client != 0:
            raise RuntimeError("Existing scene loader requires isolated PyBullet client 0.")
        loaded = load_industrial_kitting_scene(scene)
        robot = UR5E_HANDE_KITTING_CONFIG
        for joint, value in zip(robot.arm_joint_indices + robot.gripper_joint_indices,
                                robot.home_joints + robot.gripper_open_positions):
            p.resetJointState(loaded["robot_id"], joint, value, physicsClientId=client)
        capture = p.getCameraImage(cfg["width_px"], cfg["height_px"],
                                   viewMatrix=view, projectionMatrix=projection,
                                   renderer=p.ER_TINY_RENDERER,
                                   flags=p.ER_SEGMENTATION_MASK_OBJECT_AND_LINKINDEX,
                                   physicsClientId=client, **cfg["lighting"])
    finally:
        p.disconnect(client)
    rgb = np.asarray(capture[2], dtype=np.uint8).reshape(cfg["height_px"], cfg["width_px"], 4)[:, :, :3].copy()
    segmentation = np.asarray(capture[4]).reshape(cfg["height_px"], cfg["width_px"])
    rgb[segmentation == -1] = cfg["background_rgb"]
    image = Image.fromarray(rgb)
    _draw_overlays(image, descriptor, cfg, view, projection)
    output = io.BytesIO()
    image.save(output, format="PNG", compress_level=9, optimize=False)
    png = output.getvalue()
    manifest = {
        "schema": "industrial_kitting_pybullet_visual_manifest", "schema_version": 1,
        "renderer": "pybullet.ER_TINY_RENDERER", "render_version": RENDER_VERSION,
        "renderer_source_sha256": sha256_bytes(Path(__file__).read_bytes()),
        "purpose": "task_context_only; candidate primary VLM image, not connected to Gemini",
        "reference_layout": {"id": REFERENCE_LAYOUT_ID, "poses": copy.deepcopy(REFERENCE_POSES),
                             "notice": REFERENCE_NOTICE, "evaluated": False, "optimal": False,
                             "robot_pose": "configured HOME; open Hand-E",
                             "arm_joint_indices": robot.arm_joint_indices, "arm_joint_positions_rad": robot.home_joints,
                             "gripper_joint_indices": robot.gripper_joint_indices,
                             "gripper_positions_m": robot.gripper_open_positions},
        "render": cfg, "view_matrix_column_major": list(view),
        "projection_matrix_column_major": list(projection),
        "image": {"mode": "RGB", "mime_type": "image/png", "size_px": list(image.size),
                  "sha256": sha256_bytes(png), "pixels_sha256": sha256_bytes(image.tobytes())},
        "environment": {"pybullet_version": importlib.metadata.version("pybullet"),
                        "pybullet_api_version": p.getAPIVersion(), "python": platform.python_version(),
                        "platform": platform.platform(), "numpy": np.__version__, "pillow": PIL.__version__},
        "resources": resources,
        "source": descriptor["source"],
        "scene_loader_source_sha256": sha256_bytes((ROOT / "src/thesis/benchmarks/industrial_kitting_pybullet.py").read_bytes()),
    }
    manifest["manifest_sha256"] = sha256_bytes(canonical_json_bytes(manifest))
    canonical_json_bytes(manifest)
    return png, manifest
