"""Versioned, JSON-only task context. No provider or optimizer integration."""
from __future__ import annotations

import copy
import hashlib
import io
import json
from pathlib import Path

CONTEXT_VERSION = "case1_topdown_v1"
ROOT = Path(__file__).resolve().parents[3]
RESOURCE_NAMES = ("robot", "station_A", "station_B", "station_C", "tray")
REFERENCE_POSES = {
    "robot": {"x": 0.0, "y": -0.25, "yaw": 0.0},
    "station_A": {"x": -0.35, "y": 0.05, "yaw": 0.0},
    "station_B": {"x": 0.0, "y": 0.05, "yaw": 0.0},
    "station_C": {"x": 0.35, "y": 0.05, "yaw": 0.0},
    "tray": {"x": 0.0, "y": 0.28, "yaw": 0.0},
}


def canonical_json_bytes(value):
    """Stable key ordering, strict finite JSON, no timestamp or filesystem path."""
    return json.dumps(value, sort_keys=True, separators=(",", ":"),
                      ensure_ascii=True, allow_nan=False).encode("utf-8")


def sha256_bytes(data):
    return hashlib.sha256(data).hexdigest()


def descriptor_sha256(descriptor):
    return sha256_bytes(canonical_json_bytes(descriptor))


def visual_asset_path(relative_path):
    path = (ROOT / relative_path).resolve()
    visual_root = (ROOT / "assets/industrial_kitting/meshes/visual").resolve()
    if not path.is_relative_to(visual_root) or path.suffix.lower() != ".stl":
        raise ValueError("Only existing industrial-kitting visual STL assets are allowed.")
    return path


def default_render_config():
    return {
        "backend": "FigureCanvasAgg",
        "width_px": 1200, "height_px": 900, "dpi": 100,
        "viewport_px": [60, 90, 1080, 720],
        "xlim_m": [-0.675, 0.675], "ylim_m": [-0.45, 0.45],
        "tick_spacing_m": 0.10,
        "camera": {"projection": "orthographic_xy", "eye_m": [0.0, 0.0, 2.75],
                   "target_m": [0.0, 0.0, 0.75], "up": [0.0, 1.0, 0.0]},
        "font": "DejaVuSans.ttf", "font_size_pt": 10,
        "linewidth_pt": 1.0, "antialiased": False,
        "palette": {"robot": "#595959", "A": "#0072B2", "B": "#009E73",
                    "C": "#D55E00", "tray": "#CC79A7", "table": "#F2F2F2",
                    "axes": "#202020", "background": "#FFFFFF"},
        "label_offset_m": [0.0, -0.10],
        "ylabel_axes_position": [-0.040, 0.5],
        "png": {"mode": "RGB", "compress_level": 9, "optimize": False},
        "draw_order": ["table", "axes", "resources", "source_meshes", "goal_envelopes", "labels"],
        "goal_representation": "dashed_projected_mesh_xy_bounds",
    }


def build_scene_context_descriptor(benchmark_definition=None, reference_candidate=None,
                                   render_config=None):
    """Extract geometry/task only; never include evaluator outputs or grasp/IK data."""
    from thesis.benchmarks.industrial_kitting_task import build_industrial_kitting_benchmark_definition
    from thesis.benchmarks.industrial_kitting_layout import resolve_candidate

    benchmark = (build_industrial_kitting_benchmark_definition()
                 if benchmark_definition is None else copy.deepcopy(benchmark_definition))
    reference = copy.deepcopy(REFERENCE_POSES if reference_candidate is None else reference_candidate)
    if set(reference) != set(RESOURCE_NAMES):
        raise ValueError("Reference must contain exactly the five task resources.")
    resolved = resolve_candidate(benchmark, reference)
    resources = {}
    for name in RESOURCE_NAMES:
        definition = benchmark["resources"][name]
        resources[name] = {
            "role": "logical_source_frame" if name.startswith("station_") else name,
            "reference_pose": reference[name],
            "world_transform": resolved["resolved_scene"]["resources"][name]["world_transform"],
        }
        if name == "robot":
            resources[name]["footprint"] = copy.deepcopy(definition["footprint"])
        else:
            resources[name]["dimensions_m"] = list(definition["dimensions"])
        if name == "tray":
            resources[name]["geometry"] = copy.deepcopy(definition["geometry"])

    mesh_manifest = json.loads(
        (ROOT / "assets/industrial_kitting/meshes/mesh_manifest.json").read_text(encoding="utf-8"))
    components = {}
    for task in benchmark["task_sequence"]:
        name, slot = task["component"], task["destination_slot"]
        definition = benchmark["components"][name]
        geometry = definition["geometry"]
        path = geometry["visual_mesh"].replace("\\", "/")
        components[name] = {
            "label": definition["label"], "source_resource": definition["source_resource"],
            "destination_slot": slot, "visual_mesh": path,
            "visual_mesh_sha256": sha256_bytes(visual_asset_path(path).read_bytes()),
            "mesh_scale_to_m": list(geometry["mesh_scale_to_m"]),
            "local_mesh_bounds_m": {
                key: [float(v) * float(s) for v, s in zip(
                    mesh_manifest["components"][name]["mesh"][manifest_key],
                    geometry["mesh_scale_to_m"])]
                for key, manifest_key in (("min_m", "bbox_min_mm"), ("max_m", "bbox_max_mm"),
                                          ("size_m", "bbox_size_mm"))
            },
            "source_world_transform": resolved["resolved_scene"]["components"][name]["world_transform"],
            "goal_world_transform": resolved["resolved_task"]["slots"][slot]["goal_object_world_transform"],
            "slot_world_transform": resolved["resolved_task"]["slots"][slot]["world_transform"],
        }
    descriptor = {
        "schema": "industrial_kitting_visual_context", "schema_version": 1,
        "context_version": CONTEXT_VERSION,
        "purpose": "task_context_only",
        "reference_notice": "Reference arrangement only; all five resource poses remain decision variables",
        "frame": {"units": "m", "yaw_units": "rad", "positive_x": "right",
                  "positive_y": "up", "positive_yaw": "counterclockwise", "surface_z_m": 0.75},
        "table": copy.deepcopy(benchmark["environment"]["table"]),
        "resources": resources, "components": components,
        "task_order": ["HOME", "A", "B", "C", "HOME"],
        "render": copy.deepcopy(default_render_config() if render_config is None else render_config),
        "source": {
            "benchmark_definition_sha256": descriptor_sha256(benchmark),
            "mesh_manifest_sha256": sha256_bytes(
                (ROOT / "assets/industrial_kitting/meshes/mesh_manifest.json").read_bytes()),
            "freeze_tag": "case1-core-v1.0",
            "freeze_commit": "f349dc0fa6f174b3a9fb7027393b9422403d6302",
        },
    }
    canonical_json_bytes(descriptor)
    return descriptor


def visual_context_metadata(descriptor, png_bytes, render_provenance):
    """Build a self-hashed manifest without hashing its own hash field."""
    from PIL import Image
    with Image.open(io.BytesIO(png_bytes)) as image:
        image.load()
        size, mode = list(image.size), image.mode
        pixel_hash = sha256_bytes(image.tobytes())
    manifest = {
        "schema": "industrial_kitting_visual_manifest", "schema_version": 1,
        "context_version": descriptor["context_version"],
        "render_version": CONTEXT_VERSION,
        "descriptor": copy.deepcopy(descriptor),
        "descriptor_sha256": descriptor_sha256(descriptor),
        "image": {"mime_type": "image/png", "size_px": size, "mode": mode,
                  "sha256": sha256_bytes(png_bytes), "pixels_sha256": pixel_hash},
        "provenance": copy.deepcopy(render_provenance),
    }
    manifest["manifest_sha256"] = descriptor_sha256(manifest)
    return manifest


def load_visual_context(png_path, manifest_path):
    """Read-only integrity check for local rendering artifacts; no runtime wiring."""
    manifest = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
    expected = manifest.pop("manifest_sha256")
    if descriptor_sha256(manifest) != expected:
        raise ValueError("Visual manifest SHA-256 mismatch.")
    manifest["manifest_sha256"] = expected
    if (manifest["schema"] != "industrial_kitting_visual_manifest"
            or manifest["schema_version"] != 1 or manifest["render_version"] != CONTEXT_VERSION
            or manifest["context_version"] != CONTEXT_VERSION):
        raise ValueError("Unsupported visual manifest version.")
    if descriptor_sha256(manifest["descriptor"]) != manifest["descriptor_sha256"]:
        raise ValueError("Visual descriptor SHA-256 mismatch.")
    png_bytes = Path(png_path).read_bytes()
    if sha256_bytes(png_bytes) != manifest["image"]["sha256"]:
        raise ValueError("Visual PNG SHA-256 mismatch.")
    checked = visual_context_metadata(manifest["descriptor"], png_bytes, manifest["provenance"])
    if checked != manifest:
        raise ValueError("Visual image metadata mismatch.")
    return png_bytes, manifest
