"""Composite v2 reference image. Keeps the v1 diagnostic renderer unchanged."""
from __future__ import annotations

import copy
import io
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
import pybullet as p

from thesis.visualization import industrial_kitting_pybullet_renderer as v1

RENDER_VERSION = "case1_pybullet_composite_v2"


def fixed_render_config():
    cfg = v1.fixed_render_config()
    cfg.pop("camera")
    cfg["width_px"], cfg["height_px"] = 1600, 1000
    cfg["panels"] = {
        "main": {"viewport_px": [16, 64, 1248, 920],
                 "camera": {"projection": "perspective", "eye_m": [0.0, 0.6, 3.5],
                            "target_m": [0.0, 0.0, 0.75], "up": [0.0, 1.0, 0.0],
                            "fov_deg": 19.5, "near_m": 0.05, "far_m": 5.0}},
        "inset": {"viewport_px": [1276, 96, 308, 340],
                  "camera": {"projection": "perspective", "eye_m": [1.1, -1.4, 1.95],
                             "target_m": [0.12, -0.12, 1.16], "up": [0.0, 0.0, 1.0],
                             "fov_deg": 40.0, "near_m": 0.05, "far_m": 5.0}},
    }
    cfg["composition"] = {"pixel_origin": "top_left", "resize": False,
                          "panels": "two cameras, same loaded scene and identical HOME pose",
                          "inset_border_rgb": [90, 90, 90], "inset_border_width_px": 2}
    cfg["text_overlay"] = {"font": "Pillow.ImageFont.load_default()", "size_px": 18,
                           "title_size_px": 24, "color_rgb": [32, 32, 32]}
    cfg["slot_overlay"] = {"representation": "labels at resolved slot frames; no added geometry"}
    return cfg


def _matrices(panel):
    camera = panel["camera"]
    _, _, width, height = panel["viewport_px"]
    view = p.computeViewMatrix(camera["eye_m"], camera["target_m"], camera["up"])
    projection = p.computeProjectionMatrixFOV(camera["fov_deg"], width/height,
                                             camera["near_m"], camera["far_m"])
    return list(view), list(projection)


def _project(xyz, panel):
    _, _, width, height = panel["viewport_px"]
    matrix = np.asarray(panel["projection_matrix_column_major"]).reshape(4, 4, order="F") @ np.asarray(
        panel["view_matrix_column_major"]).reshape(4, 4, order="F")
    clip = matrix @ [*xyz, 1.0]
    return ((clip[:2]/clip[3] + [1.0, -1.0]) * [width/2, -height/2]).tolist()


def _capture(panel, cfg, client):
    _, _, width, height = panel["viewport_px"]
    capture = p.getCameraImage(width, height, viewMatrix=panel["view_matrix_column_major"],
                               projectionMatrix=panel["projection_matrix_column_major"],
                               renderer=p.ER_TINY_RENDERER,
                               flags=p.ER_SEGMENTATION_MASK_OBJECT_AND_LINKINDEX,
                               physicsClientId=client, **cfg["lighting"])
    rgb = np.asarray(capture[2], dtype=np.uint8).reshape(height, width, 4)[:, :, :3].copy()
    segmentation = np.asarray(capture[4]).reshape(height, width)
    rgb[segmentation == -1] = cfg["background_rgb"]
    return Image.fromarray(rgb), segmentation


def _overlays(image, descriptor, cfg, panel, main):
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default(size=cfg["text_overlay"]["size_px"] if main else 11)
    overlay = cfg["station_overlay"]
    for name, color in zip(("station_A", "station_B", "station_C"), overlay["colors_rgb"]):
        station = descriptor["resources"][name]
        dx, dy = station["dimensions_m"][:2]
        transform = np.asarray(station["world_transform"])
        corners = []
        for x, y in ((-dx/2, -dy/2), (dx/2, -dy/2), (dx/2, dy/2), (-dx/2, dy/2)):
            world = transform @ [x, y, 0.0, 1.0]
            world[2] = overlay["z_m"]
            corners.append(np.asarray(_project(world[:3], panel)))
        for start, end in zip(corners, corners[1:] + corners[:1]):
            for i in range(overlay["dash_count_per_edge"]):
                a = start + (end-start)*i/overlay["dash_count_per_edge"]
                b = start + (end-start)*(i+0.5)/overlay["dash_count_per_edge"]
                draw.line([tuple(a), tuple(b)], fill=tuple(color), width=2 if main else 1)
        if main:
            draw.text(tuple(corners[3] + [0, -26]), name, fill=tuple(color), font=font)
    if main:
        for name, component in descriptor["components"].items():
            color = tuple(overlay["colors_rgb"][ord(name[-1])-ord("A")])
            xyz = np.asarray(component["slot_world_transform"])[:3, 3]
            x, y = _project(xyz, panel)
            draw.text((x-24, y-10), "slot " + name[-1], font=font, fill=color)
        xyz = np.asarray(descriptor["resources"]["tray"]["world_transform"])[:3, 3]
        x, y = _project(xyz + [0, 0.125, 0], panel)
        draw.text((x-20, y-24), "tray", font=font, fill=(130, 55, 110))


def render_pybullet_composite_context_png():
    """Return a single RGB PNG and v2 manifest; no simulation or VLM calls."""
    if Path.cwd().resolve() != v1.ROOT:
        raise ValueError("Run from the repository root.")
    if p.isConnected(0):
        raise RuntimeError("PyBullet client 0 is occupied; use an isolated process.")
    benchmark = v1.build_industrial_kitting_benchmark_definition()
    descriptor = v1.build_scene_context_descriptor(benchmark)
    scene = v1._reference_scene(benchmark, descriptor)
    resources = v1._visual_resources(scene, descriptor)
    cfg = fixed_render_config()
    for panel in cfg["panels"].values():
        panel["view_matrix_column_major"], panel["projection_matrix_column_major"] = _matrices(panel)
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
        captures = {name: _capture(panel, cfg, client) for name, panel in cfg["panels"].items()}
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
        panel_image = captures[name][0]
        _overlays(panel_image, descriptor, cfg, panel, main=name == "main")
        image.paste(panel_image, tuple(panel["viewport_px"][:2]))
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default(size=18)
    title_font = ImageFont.load_default(size=24)
    draw.text((20, 12), "Case 1 | Kitting reference scene", font=title_font, fill=(32, 32, 32))
    draw.text((20, 42), "Reference only - not evaluated or optimal. All five resource poses remain decision variables.", font=font, fill=(32, 32, 32))
    draw.text((1276, 68), "UR5e + Hand-E | 3D", font=font, fill=(32, 32, 32))
    x, y, width, height = cfg["panels"]["inset"]["viewport_px"]
    draw.rectangle([x-2, y-2, x+width+1, y+height+1], outline=(90, 90, 90), width=2)
    legend = "Same reference pose\nHOME / gripper open\n\nDashed colored frames:\nlogical source stations\n(no physical fixtures).\n\nSlot labels: targets\nin the real tray.\n\nMain view: near top-down\n+x right / +y up\n\nNo simulation or\nfeasibility inference."
    draw.multiline_text((1276, 464), legend, font=font, fill=(32, 32, 32), spacing=6)
    output = io.BytesIO()
    image.save(output, format="PNG", compress_level=9, optimize=False)
    png = output.getvalue()
    manifest = {
        "schema": "industrial_kitting_pybullet_visual_manifest", "schema_version": 2,
        "renderer": "pybullet.ER_TINY_RENDERER", "render_version": RENDER_VERSION,
        "renderer_source_sha256": v1.sha256_bytes(Path(__file__).read_bytes()),
        "v1_helper_source_sha256": v1.sha256_bytes(Path(v1.__file__).read_bytes()),
        "purpose": "task_context_only; candidate primary VLM image, not connected to Gemini",
        "reference_layout": {"id": v1.REFERENCE_LAYOUT_ID, "poses": copy.deepcopy(v1.REFERENCE_POSES),
                             "notice": v1.REFERENCE_NOTICE, "evaluated": False, "optimal": False,
                             "robot_pose": "configured HOME; open Hand-E; identical in both panels",
                             "arm_joint_indices": robot.arm_joint_indices, "arm_joint_positions_rad": robot.home_joints,
                             "gripper_joint_indices": robot.gripper_joint_indices,
                             "gripper_positions_m": robot.gripper_open_positions},
        "render": cfg, "resources": resources,
        "slots": {component["destination_slot"]: {"world_transform": component["slot_world_transform"],
                  "display": "target label only, no added physical geometry"}
                  for component in descriptor["components"].values()},
        "diagnostics": {"main_visible_component_pixels_before_overlays": visible_components},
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
