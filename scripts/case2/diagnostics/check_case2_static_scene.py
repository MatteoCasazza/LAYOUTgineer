"""Case 2 DIRECT static-scene diagnostic; no CAD writes or simulation."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))

from thesis.benchmarks.case2_static_scene import build_case2_static_scene
from thesis.benchmarks.case2_static_pybullet import (
    direct_connection, load_case2_static_scene, set_snapshot, diagnose_snapshot,
    qualify_mesh_primitive_queries, capture_png, provenance,
)
from thesis.experiments.industrial_kitting_visual_input import sha256_bytes


def run_diagnostic(output_dir=None, scene_version="v1"):
    scene = build_case2_static_scene(scene_version)
    output = None if output_dir is None else Path(output_dir).resolve()
    # Reports/previews belong in results, never under CAD/code/Case 1.
    if output is not None and not output.is_relative_to(ROOT / "results/case2"):
        raise ValueError("Diagnostic outputs must be under results/case2")
    report = {"schema": "case2_static_direct_report_v1", "scene_version":scene_version, "scene": scene, "snapshots": {}, "images": {}}
    with direct_connection():
        loaded = load_case2_static_scene(scene)
        report["query_qualification"] = qualify_mesh_primitive_queries(scene, loaded)
        report["resources"] = loaded["resources"]
        report["provenance"] = provenance(scene)
        for snapshot in ("source", "assembled"):
            set_snapshot(scene, loaded, snapshot)
            report["snapshots"][snapshot] = diagnose_snapshot(scene, loaded)
            if output is not None:
                output.mkdir(parents=True,exist_ok=True)
                for view in ("top", "isometric"):
                    filename = f"{snapshot}_{view}.png"
                    image = capture_png(scene, loaded, view)
                    image.save(output/filename,format="PNG",compress_level=9,optimize=False)
                    report["images"][filename] = {"sha256": sha256_bytes((output/filename).read_bytes()),
                                                  "size_px": list(image.size)}
    report["status"] = "PASS_STATIC_SCENE"
    report["collision_certificate"] = "Source bounds prove no initial positive-volume overlap; assembled mesh pairs use existing CAD evidence only"
    if output is not None:
        (output/"static_scene_report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir",type=Path,default=ROOT/"results/case2/static_scene")
    parser.add_argument("--scene-version",choices=("v1","v2"),default="v1")
    args = parser.parse_args()
    try:
        result = run_diagnostic(args.output_dir, args.scene_version)
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}",file=sys.stderr)
        sys.exit(1)
    print(result["status"])
    print("Scene version:",result["scene_version"], "| bodies:",len(result["scene"]["physical_objects"]),"| resources:",len(result["resources"]))
    print("Source pairs:",len(result["snapshots"]["source"]["pair_checks"]),"| geometric separation checked; finite metre AABBs; masses=0")
    print("Assembled: same body IDs; P0 fixed; internal mesh/mesh queries not certified")
    print("DIRECT only; no simulation, robot, grasp, task sequence, planning or optimization")
    print(f"Output: {args.output_dir}")
