"""Measurements only: local-frame visual and configured proxy AABBs.

No derived URDF, Bullet connection, geometry edits or acceptance thresholds.
"""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import zipfile

import numpy as np

from thesis.benchmarks.case2_fanuc_proxy_pybullet import (
    PROXY_PATH, coverage, digest, visual_triangles,
)

AXES = ("x", "y", "z")


def measure_link(triangles, primitives):
    triangles = np.asarray(triangles, dtype=float)
    if triangles.ndim != 3 or triangles.shape[1:] != (3, 3) or not len(triangles):
        raise ValueError("Expected nonempty triangle array of shape (N, 3, 3)")
    if not np.all(np.isfinite(triangles)) or not primitives:
        raise ValueError("Non-finite triangles or empty proxy")
    # Reuse the existing whole-triangle containment check. It also validates
    # positive box dimensions, finite coordinates and unrotated v1 boxes.
    containment = coverage(triangles, primitives)
    points = triangles.reshape(-1, 3)
    visual_min, visual_max = points.min(axis=0), points.max(axis=0)
    centers = np.array([s["xyz_m"] for s in primitives])
    half = np.array([s["size_m"] for s in primitives]) / 2
    proxy_min = (centers - half).min(axis=0)
    proxy_max = (centers + half).max(axis=0)
    # Signed outward offsets: negative values expose an under-envelope.
    # Round mm outputs to 9 decimals solely to remove floating-point tie noise.
    lower = np.round((visual_min - proxy_min) * 1000, 9)
    upper = np.round((proxy_max - visual_max) * 1000, 9)
    size_increase = np.round(((proxy_max - proxy_min) - (visual_max - visual_min)) * 1000, 9)
    return {
        "visual_aabb_m": {"min_xyz": visual_min.tolist(), "max_xyz": visual_max.tolist()},
        "proxy_union_aabb_m": {"min_xyz": proxy_min.tolist(), "max_xyz": proxy_max.tolist()},
        "visual_size_mm": ((visual_max - visual_min) * 1000).tolist(),
        "proxy_size_mm": ((proxy_max - proxy_min) * 1000).tolist(),
        "outward_expansion_mm": {
            axis: {"negative_side": float(lower[i]), "positive_side": float(upper[i])}
            for i, axis in enumerate(AXES)
        },
        "size_increase_mm": dict(zip(AXES, size_increase.tolist())),
        "max_outward_expansion_mm": float(max(0, lower.max(), upper.max())),
        "max_size_increase_mm": float(max(0, size_increase.max())),
        "proxy_box_count": len(primitives),
        "coverage": {**containment, "all_visual_triangles_covered": containment["uncovered_triangles"] == 0},
    }


def summarize(links):
    if not links:
        raise ValueError("No measured links")
    # Canonical input link order breaks ties; no arbitrary acceptance limit.
    ordered = sorted(links, key=lambda name: -links[name]["max_outward_expansion_mm"])
    maximum = links[ordered[0]]["max_outward_expansion_mm"]
    return {
        "global_max_outward_expansion_mm": maximum,
        "global_max_size_increase_mm": max(v["max_size_increase_mm"] for v in links.values()),
        "links_at_global_max": [name for name in ordered if links[name]["max_outward_expansion_mm"] == maximum],
        "top_five_most_conservative": [
            {"link": name, "max_outward_expansion_mm": links[name]["max_outward_expansion_mm"],
             "max_size_increase_mm": links[name]["max_size_increase_mm"]}
            for name in ordered[:5]
        ],
        "all_visual_triangles_covered": all(v["coverage"]["all_visual_triangles_covered"] for v in links.values()),
        "total_triangles": sum(v["coverage"]["triangles"] for v in links.values()),
        "total_uncovered_triangles": sum(v["coverage"]["uncovered_triangles"] for v in links.values()),
    }


def audit(source_urdf, source_zip, config_path=PROXY_PATH):
    """Read source XML/ZIP in memory, with provenance and unchanged-input checks."""
    paths = tuple(map(Path, (source_urdf, source_zip, config_path)))
    before = tuple(map(digest, paths))
    config = json.loads(paths[2].read_text(encoding="utf-8"))
    if before[:2] != (config["source_urdf_sha256"], config["source_zip_sha256"]):
        raise ValueError("Source hashes differ from audited proxy inputs")
    robot = ET.parse(paths[0]).getroot()
    links = {}
    with zipfile.ZipFile(paths[1]) as archive:
        # Follow original link order, independent of JSON key ordering.
        for link in robot.findall("link"):
            name = link.get("name")
            if name not in config["links"]:
                continue
            visuals = link.findall("visual")
            if len(visuals) != 1:
                raise ValueError(f"Expected one audited visual for {name}")
            triangles = visual_triangles(archive.read(f"visual/{name}.dae"), visuals[0])
            links[name] = measure_link(triangles, config["links"][name]["primitives"])
    if set(links) != set(config["links"]):
        raise ValueError("Some configured robot links were not measured")
    if tuple(map(digest, paths)) != before:
        raise RuntimeError("Audit inputs changed during measurement")
    return {
        "audit_schema_version": 1,
        "proxy_version": config["proxy_version"],
        "frame": "Each original URDF link local frame; COLLADA node, visual scale and visual origin applied.",
        "units": {"aabb": "m", "expansion_and_size": "mm"},
        "metric_definitions": {
            "negative_side": "(visual_min - proxy_min) * 1000; signed outward expansion",
            "positive_side": "(proxy_max - visual_max) * 1000; signed outward expansion",
            "max_outward_expansion_mm": "Maximum nonnegative outward expansion over six AABB sides",
            "max_size_increase_mm": "Maximum nonnegative total AABB size increase over X/Y/Z",
            "ranking": "Descending max_outward_expansion_mm; ties follow original URDF link order",
            "mm_reporting_precision": "9 decimal places; numerical rounding only, not an acceptance threshold",
        },
        "limitations": [
            "AABB extrema alone do not measure local over-coverage inside the visual AABB, concavities or Hausdorff distance.",
            "Configured box geometry includes its existing padding once; runtime Bullet margins are excluded.",
            "No conservativeness PASS/FAIL threshold; no manufacturer certification or cell/dynamics qualification.",
            "Only the seven mesh-plus-box robot links are measured; vacuum cylinders and empty frames are excluded.",
        ],
        "input_sha256": {"source_urdf": before[0], "source_zip": before[1], "proxy_config": before[2]},
        "inputs_unchanged": True,
        "links": links,
        "summary": summarize(links),
    }


def format_diagnostic(report):
    lines = [f"Proxy: {report['proxy_version']}", "Frame: link locale; AABB in m, espansioni in mm.",
             "Link | visual min -> max [m] | proxy min -> max [m] | -X +X -Y +Y -Z +Z [mm] | max lato / incremento dimensione [mm]"]
    for name, row in report["links"].items():
        visual, proxy = row["visual_aabb_m"], row["proxy_union_aabb_m"]
        vector = lambda values: "(" + ", ".join(f"{x:.9f}" for x in values) + ")"
        sides = " ".join(f"{row['outward_expansion_mm'][a][side]:.6f}" for a in AXES for side in ("negative_side", "positive_side"))
        lines.append(f"{name} | {vector(visual['min_xyz'])} -> {vector(visual['max_xyz'])} | "
                     f"{vector(proxy['min_xyz'])} -> {vector(proxy['max_xyz'])} | {sides} | "
                     f"{row['max_outward_expansion_mm']:.6f} / {row['max_size_increase_mm']:.6f}")
    summary = report["summary"]
    lines.extend([
        f"Massimo globale per lato: {summary['global_max_outward_expansion_mm']:.6f} mm; incremento dimensione: {summary['global_max_size_increase_mm']:.6f} mm.",
        "Top 5 (parita in ordine URDF): " + ", ".join(x["link"] for x in summary["top_five_most_conservative"]),
        f"Copertura: {summary['total_triangles']} triangoli, {summary['total_uncovered_triangles']} non coperti.",
        "Nessuna soglia di accettazione. Gli AABB non quantificano il sovrainviluppo locale nelle concavita; margini Bullet esclusi.",
    ])
    return "\n".join(lines)
