"""Clean v3 composite of physical scene captures; no graphic annotations."""
from __future__ import annotations

import copy
import io
from pathlib import Path

import numpy as np
from PIL import Image
import pybullet as p

from thesis.visualization import industrial_kitting_pybullet_renderer as v1
from thesis.visualization import industrial_kitting_pybullet_composite_renderer as v2

RENDER_VERSION = "case1_pybullet_composite_clean_v3"


def fixed_render_config():
    """Keep v2 cameras, lighting, dimensions and viewports, omitting annotation."""
    cfg = v2.fixed_render_config()
    for key in ("station_overlay", "text_overlay", "slot_overlay"):
        cfg.pop(key)
    for key in ("inset_border_rgb", "inset_border_width_px"):
        cfg["composition"].pop(key)
    cfg["annotation_mode"] = "clean_scene_only"
    cfg["composition"]["inset_border"] = False
    cfg["composition"]["pixel_content"] = "unaltered RGB captures on fixed white canvas; no drawing or resizing"
    return cfg


def render_pybullet_clean_context_png():
    """Return clean RGB PNG bytes and a versioned manifest; no simulation/VLM."""
    if Path.cwd().resolve() != v1.ROOT:
        raise ValueError("Run from the repository root.")
    if p.isConnected(0):
        raise RuntimeError("PyBullet client 0 is occupied; use an isolated process.")
    benchmark = v1.build_industrial_kitting_benchmark_definition()
    descriptor = v1.build_scene_context_descriptor(benchmark)
    scene = v1._reference_scene(benchmark, descriptor)
    physical_names = {"robot", *(obj["name"] for obj in scene["physical_objects"])}
    resources = [resource for resource in v1._visual_resources(scene, descriptor)
                 if resource["name"] in physical_names]
    cfg = fixed_render_config()
    for panel in cfg["panels"].values():
        panel["view_matrix_column_major"], panel["projection_matrix_column_major"] = v2._matrices(panel)
    client = p.connect(p.DIRECT)
    if client < 0:
        raise RuntimeError("Could not connect PyBullet DIRECT.")
    try:
        if client != 0:
            raise RuntimeError("Existing scene loader requires isolated PyBullet client 0.")
        loaded = v1.load_industrial_kitting_scene(scene)
        robot = v1.UR5E_HANDE_KITTING_CONFIG
        for joint, value in zip(robot.arm_joint_indices + robot.gripper_joint_indices,
                                robot.home_joints + robot.gripper_open_positions):
            p.resetJointState(loaded["robot_id"], joint, value, physicsClientId=client)
        captures = {name: v2._capture(panel, cfg, client) for name, panel in cfg["panels"].items()}
        visible_components = {
            name: int(np.count_nonzero((captures["main"][1] >= 0) &
                       ((captures["main"][1] & ((1 << 24)-1)) == body)))
            for name, body in loaded["object_ids"].items() if name.startswith("component_")}
    finally:
        p.disconnect(client)
    if any(count == 0 for count in visible_components.values()):
        raise RuntimeError("Main camera must show all three CAD components.")
    image = Image.new("RGB", (cfg["width_px"], cfg["height_px"]), tuple(cfg["background_rgb"]))
    for name, panel in cfg["panels"].items():
        image.paste(captures[name][0], tuple(panel["viewport_px"][:2]))
    output = io.BytesIO()
    image.save(output, format="PNG", compress_level=9, optimize=False)
    png = output.getvalue()
    manifest = {
        "schema": "industrial_kitting_pybullet_visual_manifest", "schema_version": 3,
        "renderer": "pybullet.ER_TINY_RENDERER", "render_version": RENDER_VERSION,
        "annotation_mode": "clean_scene_only",
        "textual_context_policy": "Names, coordinates, task and constraints remain in the textual prompt; none are drawn in the PNG. No prompt or VLM integration is changed.",
        "logical_stations": "Source frames only; no physical station/fixture bodies exist in the current scene and none are displayed or added.",
        "physical_markers_added": False,
        "renderer_source_sha256": v1.sha256_bytes(Path(__file__).read_bytes()),
        "v1_helper_source_sha256": v1.sha256_bytes(Path(v1.__file__).read_bytes()),
        "v2_capture_helper_source_sha256": v1.sha256_bytes(Path(v2.__file__).read_bytes()),
        "purpose": "clean scene for future multimodal task context; not connected to Gemini",
        "reference_layout": {"id": v1.REFERENCE_LAYOUT_ID, "poses": copy.deepcopy(v1.REFERENCE_POSES),
                             "notice": v1.REFERENCE_NOTICE, "evaluated": False, "optimal": False,
                             "robot_pose": "configured HOME; open Hand-E; identical in both panels",
                             "arm_joint_indices": robot.arm_joint_indices, "arm_joint_positions_rad": robot.home_joints,
                             "gripper_joint_indices": robot.gripper_joint_indices,
                             "gripper_positions_m": robot.gripper_open_positions},
        "render": cfg, "resources": resources,
        "diagnostics": {"main_visible_component_pixels": visible_components},
        "image": {"mode": "RGB", "mime_type": "image/png", "size_px": list(image.size),
                  "sha256": v1.sha256_bytes(png), "pixels_sha256": v1.sha256_bytes(image.tobytes())},
        "environment": {"pybullet_version": v1.importlib.metadata.version("pybullet"),
                        "pybullet_api_version": p.getAPIVersion(), "python": v1.platform.python_version(),
                        "platform": v1.platform.platform(), "numpy": np.__version__, "pillow": v1.PIL.__version__},
        "source": descriptor["source"],
        "scene_loader_source_sha256": v1.sha256_bytes((v1.ROOT / "src/thesis/benchmarks/industrial_kitting_pybullet.py").read_bytes()),
    }
    manifest["manifest_sha256"] = v1.sha256_bytes(v1.canonical_json_bytes(manifest))
    v1.canonical_json_bytes(manifest)
    return png, manifest
