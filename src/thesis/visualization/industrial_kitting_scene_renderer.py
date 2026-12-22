"""Headless task diagram, using only existing geometry and FigureCanvasAgg."""
from __future__ import annotations

import copy
import io
import platform
import struct
import zlib
from pathlib import Path

import matplotlib
import numpy as np
import PIL
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.collections import PolyCollection
from matplotlib.figure import Figure
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Circle, Polygon, Rectangle
from PIL import Image

from thesis.experiments.industrial_kitting_visual_input import (
    CONTEXT_VERSION, RESOURCE_NAMES, build_scene_context_descriptor,
    canonical_json_bytes, sha256_bytes, visual_asset_path, visual_context_metadata,
)


def _mesh_vertices(mesh_bytes):
    if len(mesh_bytes) < 84:
        raise ValueError("Truncated binary STL.")
    count = struct.unpack_from("<I", mesh_bytes, 80)[0]
    if not count or len(mesh_bytes) != 84 + count * 50:
        raise ValueError("Expected a nonempty binary STL with an exact triangle count.")
    dtype = np.dtype([("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
    vertices = np.frombuffer(mesh_bytes, dtype=dtype, count=count, offset=84)["vertices"].astype(float)
    if not np.isfinite(vertices).all():
        raise ValueError("Non-finite mesh coordinates.")
    return vertices


def project_visual_mesh_xy(mesh_bytes, mesh_scale_to_m, world_transform):
    """Project actual triangles; no hull, repair, collision query or approximation."""
    vertices = _mesh_vertices(mesh_bytes)
    scale = np.asarray(mesh_scale_to_m, dtype=float)
    matrix = np.asarray(world_transform, dtype=float)
    if (scale.shape != (3,) or matrix.shape != (4, 4)
            or not np.isfinite(scale).all() or not np.isfinite(matrix).all()
            or np.any(scale <= 0)):
        raise ValueError("Invalid visual mesh scale or transform.")
    world = (vertices * scale) @ matrix[:3, :3].T + matrix[:3, 3]
    return world[:, :, :2]


def _rectangle_xy(pose, dimensions):
    dx, dy = dimensions[:2]
    local = np.array([[-dx/2, -dy/2], [dx/2, -dy/2], [dx/2, dy/2], [-dx/2, dy/2]])
    c, s = np.cos(pose["yaw"]), np.sin(pose["yaw"])
    return local @ np.array([[c, s], [-s, c]]) + [pose["x"], pose["y"]]


def render_context_png(benchmark_definition=None, reference_candidate=None,
                       render_config=None, *, descriptor=None):
    """Return (PNG bytes, JSON manifest), entirely locally and without GUI."""
    if descriptor is not None and any(
            value is not None for value in (benchmark_definition, reference_candidate, render_config)):
        raise ValueError("Pass a descriptor or builder inputs, not both.")
    descriptor = copy.deepcopy(descriptor) if descriptor is not None else build_scene_context_descriptor(
        benchmark_definition, reference_candidate, render_config)
    canonical_json_bytes(descriptor)
    if (descriptor["schema"] != "industrial_kitting_visual_context"
            or descriptor["schema_version"] != 1
            or descriptor["context_version"] != CONTEXT_VERSION
            or descriptor["purpose"] != "task_context_only"):
        raise ValueError("Unsupported task context descriptor.")
    cfg = descriptor["render"]
    if (cfg["backend"] != "FigureCanvasAgg" or cfg["font"] != "DejaVuSans.ttf"
            or cfg["png"] != {"mode": "RGB", "compress_level": 9, "optimize": False}
            or cfg["camera"]["projection"] != "orthographic_xy"):
        raise ValueError("Unsupported renderer configuration.")
    width, height, dpi = cfg["width_px"], cfg["height_px"], cfg["dpi"]
    if (type(width) is not int or type(height) is not int or not 1 <= width <= 4096
            or not 1 <= height <= 4096 or not 1 <= dpi <= 600):
        raise ValueError("Invalid raster dimensions.")
    left, bottom, vw, vh = cfg["viewport_px"]
    xmin, xmax = cfg["xlim_m"]
    ymin, ymax = cfg["ylim_m"]
    if (not 0 <= left < left + vw <= width or not 0 <= bottom < bottom + vh <= height
            or xmax <= xmin or ymax <= ymin):
        raise ValueError("Invalid viewport or world limits.")
    sx, sy = vw / (xmax-xmin), vh / (ymax-ymin)
    if not np.isclose(sx, sy, rtol=0, atol=1e-9):
        raise ValueError("Task diagram must use equal x/y scales.")
    font_path = Path(matplotlib.get_data_path()) / "fonts/ttf/DejaVuSans.ttf"
    font = FontProperties(fname=str(font_path), size=cfg["font_size_pt"])
    palette = cfg["palette"]
    meshes = {}
    bounds = {}
    for name, component in sorted(descriptor["components"].items()):
        data = visual_asset_path(component["visual_mesh"]).read_bytes()
        if sha256_bytes(data) != component["visual_mesh_sha256"]:
            raise ValueError("Visual STL SHA-256 mismatch: " + name)
        meshes[name] = data
        vertices = _mesh_vertices(data) * component["mesh_scale_to_m"]
        bounds[name] = {"min_m": vertices.min(axis=(0, 1)).tolist(),
                        "max_m": vertices.max(axis=(0, 1)).tolist(),
                        "size_m": np.ptp(vertices, axis=(0, 1)).tolist()}

    # Isolate every inherited rcParam: no pyplot, backend switch, theme or display.
    defaults = {key: value for key, value in dict.items(matplotlib.rcParamsDefault)
                if key != "backend"}
    with matplotlib.rc_context(rc=defaults):
        fig = Figure(figsize=(width/dpi, height/dpi), dpi=dpi,
                     facecolor=palette["background"])
        canvas = FigureCanvasAgg(fig)
        ax = fig.add_axes([left/width, bottom/height, vw/width, vh/height])
        ax.set_xlim(xmin, xmax)
        ax.set_ylim(ymin, ymax)
        ax.set_aspect("equal", adjustable="box")
        ax.set_autoscale_on(False)
        ax.grid(False)
        spacing = cfg["tick_spacing_m"]
        if spacing <= 0:
            raise ValueError("Tick spacing must be positive.")
        ax.set_xticks(np.arange(np.ceil(xmin/spacing), np.floor(xmax/spacing)+1) * spacing)
        ax.set_yticks(np.arange(np.ceil(ymin/spacing), np.floor(ymax/spacing)+1) * spacing)
        ax.set_xlabel("world x [m] (+x right)", fontproperties=font)
        ax.set_ylabel("world y [m] (+y up)", fontproperties=font)
        ax.yaxis.set_label_coords(*cfg["ylabel_axes_position"])
        for tick in ax.get_xticklabels() + ax.get_yticklabels():
            tick.set_fontproperties(font)
        common = {"linewidth": cfg["linewidth_pt"], "antialiased": cfg["antialiased"]}
        tx, ty, _ = descriptor["table"]["position"]
        dx, dy, _ = descriptor["table"]["dimensions"]
        ax.add_patch(Rectangle((tx-dx/2, ty-dy/2), dx, dy,
                               facecolor=palette["table"], edgecolor=palette["axes"],
                               zorder=0, **common))
        ax.axhline(0, color=palette["axes"], linewidth=0.5, zorder=1)
        ax.axvline(0, color=palette["axes"], linewidth=0.5, zorder=1)
        ax.text(0.006, -0.02, "O", fontproperties=font, zorder=8)
        for name in RESOURCE_NAMES:
            resource = descriptor["resources"][name]
            pose = resource["reference_pose"]
            if name == "robot":
                ax.add_patch(Circle((pose["x"], pose["y"]),
                                    resource["footprint"]["diameter"]/2,
                                    facecolor=palette["robot"], edgecolor=palette["axes"],
                                    zorder=2, **common))
                radius = resource["footprint"]["diameter"]/2
            else:
                color = palette[name[-1]] if name.startswith("station_") else palette["tray"]
                ax.add_patch(Polygon(_rectangle_xy(pose, resource["dimensions_m"]),
                                     closed=True, fill=name == "tray",
                                     facecolor="white", edgecolor=color,
                                     linestyle="--" if name.startswith("station_") else "-",
                                     zorder=2, **common))
                radius = resource["dimensions_m"][0] * 0.30
                if name == "tray":
                    # Draw the existing outer walls and two physical dividers.
                    wall = resource["geometry"]["wall_thickness"]
                    tdx, tdy = resource["dimensions_m"][:2]
                    gx = resource["geometry"]["vertical_divider_x"]
                    gy = resource["geometry"]["horizontal_divider_y"]
                    right_start, right_end = gx + wall/2, tdx/2 - wall
                    for ox, oy, wx, wy in (
                            (0, -(tdy-wall)/2, tdx, wall), (0, (tdy-wall)/2, tdx, wall),
                            (-(tdx-wall)/2, 0, wall, tdy-2*wall),
                            ((tdx-wall)/2, 0, wall, tdy-2*wall),
                            (gx, 0, wall, tdy-2*wall),
                            ((right_start+right_end)/2, gy, right_end-right_start, wall)):
                        c, s = np.cos(pose["yaw"]), np.sin(pose["yaw"])
                        wp = {"x": pose["x"]+c*ox-s*oy, "y": pose["y"]+s*ox+c*oy,
                              "yaw": pose["yaw"]}
                        ax.add_patch(Polygon(_rectangle_xy(wp, [wx, wy]), closed=True,
                                             facecolor=color, edgecolor="none", zorder=3))
            ax.plot([pose["x"], pose["x"]+radius*np.cos(pose["yaw"])],
                    [pose["y"], pose["y"]+radius*np.sin(pose["yaw"])],
                    color=palette["axes"] if name != "robot" else "white", linewidth=1, zorder=6)
            ox, oy = cfg["label_offset_m"]
            label = name
            if name.startswith("station_"):
                label += "\nlogical %.2f x %.2f m" % tuple(resource["dimensions_m"][:2])
            elif name == "robot":
                label += "\nUR5e + Hand-E; D=%.3f m" % resource["footprint"]["diameter"]
            else:
                label += "\n%.2f x %.2f m" % tuple(resource["dimensions_m"][:2])
            ax.text(pose["x"]+ox, pose["y"]+oy, label, ha="center",
                    va="top", fontproperties=font, zorder=8)
        for name, component in sorted(descriptor["components"].items()):
            letter = name[-1]
            source = project_visual_mesh_xy(meshes[name], component["mesh_scale_to_m"],
                                            component["source_world_transform"])
            ax.add_collection(PolyCollection(source, facecolors=palette[letter],
                                              edgecolors="none", antialiaseds=False, zorder=4))
            x, y = np.asarray(component["source_world_transform"])[:2, 3]
            extent = bounds[name]["size_m"]
            component_label = "%s\n%.1f x %.1f mm" % (letter, extent[0]*1000, extent[1]*1000)
            ax.text(x, y+0.03, component_label, color=palette[letter], ha="center",
                    fontproperties=font, zorder=8)
            goal = project_visual_mesh_xy(meshes[name], component["mesh_scale_to_m"],
                                          component["goal_world_transform"])
            lo, hi = goal.min(axis=(0, 1)), goal.max(axis=(0, 1))
            ax.add_patch(Rectangle(lo, *(hi-lo), fill=False, edgecolor=palette[letter],
                                   linestyle="--", zorder=5, **common))
            ax.text((lo[0]+hi[0])/2, hi[1]+0.007, "slot "+letter, ha="center",
                    color=palette[letter], fontproperties=font, zorder=8)
        fig.text(0.5, 0.97, "Case 1 task context: HOME -> A -> B -> C -> HOME",
                 ha="center", fontproperties=font)
        fig.text(0.5, 0.94, descriptor["reference_notice"], ha="center", fontproperties=font)
        fig.text(0.5, 0.91, "Dashed stations: logical footprints | Dashed slot boxes: target XY envelopes",
                 ha="center", fontproperties=font)
        canvas.draw()
        rgb = np.asarray(canvas.buffer_rgba())[:, :, :3].copy()
        image = Image.fromarray(rgb)
        output = io.BytesIO()
        image.save(output, format="PNG", compress_level=9, optimize=False)
        png_bytes = output.getvalue()
        fig.clear()

    provenance = {
        "renderer": "matplotlib.FigureCanvasAgg", "render_version": CONTEXT_VERSION,
        "renderer_source_sha256": sha256_bytes(Path(__file__).read_bytes()),
        "descriptor_source_sha256": sha256_bytes(
            (Path(__file__).parents[1] / "experiments/industrial_kitting_visual_input.py").read_bytes()),
        "font_sha256": sha256_bytes(font_path.read_bytes()),
        "environment": {"python": platform.python_version(), "platform": platform.platform(),
                        "matplotlib": matplotlib.__version__, "numpy": np.__version__,
                        "pillow": PIL.__version__, "zlib": zlib.ZLIB_VERSION,
                        "zlib_runtime": zlib.ZLIB_RUNTIME_VERSION},
        "component_mesh_bounds": bounds,
        "world_to_pixel": {"x_scale_px_per_m": sx, "y_scale_px_per_m": -sy,
                          "x_offset_px": left-xmin*sx, "y_offset_px": height-bottom+ymin*sy,
                          "pixel_origin": "top_left", "coordinates": "continuous_pixel_edges"},
    }
    return png_bytes, visual_context_metadata(descriptor, png_bytes, provenance)
