"""Offline candidate cup audit. Run with existing CadQuery environment."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))
from thesis.benchmarks.case2_vacuum_diameter_audit import run_audit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--diameter-mm", type=float, default=12.)
    args = parser.parse_args()
    report = run_audit(args.diameter_mm)
    output = ROOT / "results/case2/vacuum_diameter_audit/vacuum_diameter_report.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print("Candidate diameter [mm]:", report["candidate_diameter_mm"], "current unchanged:", report["current_diameter_mm"])
    for part in report["task_results"]:
        print(part["part"])
        if "geometry" in part:
            print("  Declared vacuum surface:", json.dumps(part["geometry"]))
            print("  Current tool minimum edge margin [mm]:", part["current_tool_reference_geometry"]["minimum_radial_clearance_mm"])
        else:
            print("  Top face:", json.dumps(part["terminal_surfaces"]["top"]))
            print("  Natural lateral faces:", json.dumps(part["terminal_surfaces"]["natural_sides"]))
            print("  Lateral candidates do not change current Hand-E task frames or eligibility.")
        print("  Maximum mass: not evaluated; no material/density. Holding/payload and dynamic contact: UNVALIDATED.")
    print(report["conclusion"])
    print("No robot feasibility, seal or dynamics claim. No source asset modified.")
    print("Report:", output)
    return 0  # Successful measurement, including incompatible surfaces.


if __name__ == "__main__":
    raise SystemExit(main())
