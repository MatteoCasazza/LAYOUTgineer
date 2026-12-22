"""Opt-in clean v3 image provenance and immutable cache, outside result JSON."""
import copy
import io
from pathlib import Path

from PIL import Image

from thesis.experiments.industrial_kitting_visual_input import ROOT, canonical_json_bytes, sha256_bytes
from thesis.llm.image_attachment import ImageAttachment

VISUAL_CONTEXT_ID = "pybullet_composite_clean_v3"
VISUAL_RENDER_VERSION = "case1_pybullet_composite_clean_v3"
SUPPORTED_VISUAL_CONTEXTS = ("none", VISUAL_CONTEXT_ID)
CACHE_ROOT = ROOT / "archive/visual_context/runtime"


def validate_visual_config(method, config):
    choice = config.get("visual_context", "none")
    if choice not in SUPPORTED_VISUAL_CONTEXTS:
        raise ValueError("Unsupported visual_context.")
    if method != "vlm" and ("visual_context" in config or "visual_context_metadata" in config):
        raise ValueError("visual_context is only valid for method='vlm'.")
    from thesis.experiments.industrial_kitting_v2 import is_v2_config
    if is_v2_config(config):
        if method != "vlm" or choice != VISUAL_CONTEXT_ID or config.get("mode") not in ("baseline", "rcp"):
            raise ValueError("V2 requires a clean-v3 image and a supported VLM mode.")
    elif choice != "none" and config.get("mode") != "baseline":
        raise ValueError("RCP + image requires the separate V2 campaign.")
    if choice == "none" and "visual_context_metadata" in config:
        raise ValueError("Text-only config cannot carry visual metadata.")
    return choice


def validate_visual_metadata(metadata):
    """Read-only compatibility checks; no renderer, provider or evaluator calls."""
    try:
        manifest = metadata["manifest"]
        unsigned = dict(manifest)
        expected_hash = unsigned.pop("manifest_sha256")
        if sha256_bytes(canonical_json_bytes(unsigned)) != expected_hash:
            raise ValueError("Visual manifest SHA-256 mismatch.")
        if (metadata["id"] != VISUAL_CONTEXT_ID or metadata["version"] != VISUAL_RENDER_VERSION
                or manifest["render_version"] != VISUAL_RENDER_VERSION
                or manifest["schema_version"] != 3
                or manifest["schema"] != "industrial_kitting_pybullet_visual_manifest"
                or manifest["annotation_mode"] != "clean_scene_only"
                or metadata["sha256"] != manifest["image"]["sha256"]
                or manifest["image"]["mode"] != "RGB" or manifest["image"]["size_px"] != [1600, 1000]):
            raise ValueError("Incompatible visual context id, version or image hash.")
        # Exact camera/light/encoder settings and source provenance must still match.
        from thesis.visualization import industrial_kitting_pybullet_clean_renderer as clean
        from thesis.visualization import industrial_kitting_pybullet_composite_renderer as v2
        cfg = clean.fixed_render_config()
        for panel in cfg["panels"].values():
            panel["view_matrix_column_major"], panel["projection_matrix_column_major"] = v2._matrices(panel)
        if manifest["render"] != cfg:
            raise ValueError("Visual camera/renderer configuration mismatch.")
        sources = {
            "renderer_source_sha256": "src/thesis/visualization/industrial_kitting_pybullet_clean_renderer.py",
            "v1_helper_source_sha256": "src/thesis/visualization/industrial_kitting_pybullet_renderer.py",
            "v2_capture_helper_source_sha256": "src/thesis/visualization/industrial_kitting_pybullet_composite_renderer.py",
            "scene_loader_source_sha256": "src/thesis/benchmarks/industrial_kitting_pybullet.py",
        }
        if any(manifest[key] != sha256_bytes((ROOT / path).read_bytes()) for key, path in sources.items()):
            raise ValueError("Visual renderer source mismatch.")
        for resource in manifest["resources"]:
            assets = list(resource.get("visual_assets", []))
            assets += [resource[key] for key in ("urdf", "visual_asset") if key in resource]
            for asset in assets:
                path = (ROOT / asset["path"]).resolve()
                if not path.is_relative_to(ROOT) or sha256_bytes(path.read_bytes()) != asset["sha256"]:
                    raise ValueError("Visual asset SHA-256 mismatch.")
        expected_path = f"archive/visual_context/runtime/{metadata['sha256']}.png"
        if metadata["artifact_path"] != expected_path:
            raise ValueError("Invalid visual cache path.")
    except (KeyError, TypeError, AttributeError) as exc:
        raise ValueError("Malformed visual context metadata.") from exc
    return copy.deepcopy(metadata)


def _verify_png(data, metadata):
    if sha256_bytes(data) != metadata["sha256"]:
        raise ValueError("Visual PNG SHA-256 mismatch.")
    with Image.open(io.BytesIO(data)) as image:
        image.load()
        if image.mode != "RGB" or image.size != (1600, 1000):
            raise ValueError("Invalid visual RGB image dimensions.")
        if sha256_bytes(image.tobytes()) != metadata["manifest"]["image"]["pixels_sha256"]:
            raise ValueError("Visual pixel SHA-256 mismatch.")


def prepare_visual_context(config):
    """Render once for a new run; resume strictly reads the cached exact PNG.

    Returns (serializable effective config, optional immutable attachment).
    Cache is outside results. Missing/corrupt cache never triggers a rerender.
    """
    config = copy.deepcopy(config)
    if validate_visual_config("vlm", config) == "none":
        return config, None
    metadata = config.get("visual_context_metadata")
    if metadata is None:
        from thesis.visualization.industrial_kitting_pybullet_clean_renderer import render_pybullet_clean_context_png
        data, manifest = render_pybullet_clean_context_png()
        metadata = {"id": VISUAL_CONTEXT_ID, "version": VISUAL_RENDER_VERSION,
                    "sha256": sha256_bytes(data), "manifest": manifest,
                    "artifact_path": f"archive/visual_context/runtime/{sha256_bytes(data)}.png"}
        validate_visual_metadata(metadata)
        _verify_png(data, metadata)
        path = CACHE_ROOT / f"{metadata['sha256']}.png"
        path.parent.mkdir(parents=True, exist_ok=True)
        try:
            with path.open("xb") as handle:
                handle.write(data)
        except FileExistsError:
            _verify_png(path.read_bytes(), metadata)
    else:
        metadata = validate_visual_metadata(metadata)
        path = CACHE_ROOT / f"{metadata['sha256']}.png"
        if not path.is_file():
            raise ValueError("Visual PNG cache missing; resume refuses to regenerate it.")
        data = path.read_bytes()
        _verify_png(data, metadata)
    config["visual_context_metadata"] = metadata
    return config, ImageAttachment(data=data)
