"""One real visual Gemini proposal and one evaluation; no result/checkpoint files."""
from pathlib import Path
from pprint import pprint
import json
import sys
from time import perf_counter

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))

from thesis.experiments.industrial_kitting_experiment import run_industrial_kitting_experiment
from thesis.experiments.industrial_kitting_multimodal import prepare_visual_context
from thesis.experiments.industrial_kitting_protocol import get_method_config, get_protocol


def build_smoke_config():
    """Keep pilot model, temperature and retries; reduce only search dimensions."""
    config = get_method_config(get_protocol("pilot_v1"), "vlm")
    config.update(mode="baseline", visual_context="pybullet_composite_clean_v3",
                  batch_size=1, top_k=1, max_failed=0, gemini_telemetry=True)
    return config


def print_record(record):
    print("\nProposed candidate:")
    pprint(record["candidate"], sort_dicts=False)
    evaluation = record["evaluation"]
    for key in ("in_domain", "motion_feasible", "failure_reasons"):
        print(f"{key}:", evaluation.get(key))
    print("T [s]:", evaluation.get("cycle_time_s"))
    print("A [m^2]:", evaluation.get("workcell_area_m2"))
    print("J:", record.get("objective"))


def main():
    config = build_smoke_config()
    print("Effective configuration:", flush=True)
    print(json.dumps({"protocol": "pilot_v1", "method": "vlm", "budget": 1,
                      "seed": 7, "optimizer_config": config}, indent=2, allow_nan=False), flush=True)
    records = []
    telemetry = []

    def on_checkpoint(state):
        telemetry[:] = state.get("gemini_telemetry", [])
    result = None
    status = 0
    started = perf_counter()
    try:
        # Prepare once so provenance is visible before the real request.
        # Only the runtime's existing PNG cache may be created, never results.
        config, attachment = prepare_visual_context(config)
        metadata = config["visual_context_metadata"]
        image = metadata["manifest"]["image"]
        print("Visual metadata:", flush=True)
        print(json.dumps({"id": metadata["id"], "version": metadata["version"],
                          "sha256": metadata["sha256"], "mime_type": attachment.mime_type,
                          "size_px": image["size_px"], "mode": image["mode"],
                          "num_bytes": len(attachment.data),
                          "annotation_mode": metadata["manifest"]["annotation_mode"]},
                         indent=2, allow_nan=False), flush=True)
        result = run_industrial_kitting_experiment(
            method="vlm", budget=1, seed=7, optimizer_config=config,
            visual_attachment=attachment, on_evaluation=records.append,
            on_checkpoint=on_checkpoint,
        )
        if len(records) != 1 or result["optimization_result"]["records"] != records:
            raise RuntimeError("Expected exactly one evaluation record.")
    except (Exception, KeyboardInterrupt) as exc:
        print("Smoke failed:", type(exc).__name__, file=sys.stderr, flush=True)
        return 1
    finally:
        print("Gemini telemetry:", flush=True)
        print(json.dumps(telemetry, indent=2, allow_nan=False), flush=True)
        print(f"Elapsed time [s]: {perf_counter() - started:.6f}", flush=True)
        print("Records/evaluations:", len(records), flush=True)
        for record in records:
            print_record(record)
    if result is not None and status == 0:
        optimization = result["optimization_result"]
        print("\nBest J:", optimization["best_objective"])
        print("Best candidate:")
        pprint(optimization["best_candidate"], sort_dicts=False)
    return status


if __name__ == "__main__":
    raise SystemExit(main())
