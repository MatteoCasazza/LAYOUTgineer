"""DIRECT nominal grasp interface diagnostic. No IK or motion certification."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))
from thesis.benchmarks.case2_grasp_interfaces import validate_grasp_interfaces, PASS


def run_diagnostic(output_dir=None):
    output = Path(output_dir).resolve() if output_dir is not None else None
    allowed = ROOT / "results/case2/grasp_interfaces"
    if output is not None and not output.is_relative_to(allowed):
        raise ValueError("Report must be under ignored results/case2/grasp_interfaces/")
    report = validate_grasp_interfaces()
    if output is not None:
        output.mkdir(parents=True, exist_ok=True)
        (output / "grasp_interface_report.json").write_text(
            json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "results/case2/grasp_interfaces")
    args = parser.parse_args()
    report = run_diagnostic(args.output_dir)
    print(report["status"])
    for task in report["task_results"]:
        print(task["part"], task["nominal_assignment"], task["status"])
        if "vacuum_geometry" in task:
            print("  Full disk edge clearances [m]:", json.dumps(task["vacuum_geometry"]["edge_clearance_m"]))
            print("  Axis checks:", json.dumps(task["world_axis_checks"]))
        for snapshot in task.get("hande_snapshots", []):
            print(" ", snapshot["snapshot"], "per-finger closure [m]:", snapshot["finger_commands_m"])
            print("  Robot-part exact minimum distances [m]:", json.dumps({x["link"]: x["minimum_distance_m"] for x in snapshot["robot_part_queries"]}))
            print("  Unexpected part links:", snapshot["unexpected_robot_part_links"], "unexpected self pairs:", snapshot["unexpected_self_pairs"])
        print("  Cross-tool UNVALIDATED:", task["unvalidated_alternatives"])
    print("LIMITS:")
    for limit in report["limits"]:
        print(" -", limit)
    print("Report:", args.output_dir / "grasp_interface_report.json")
    return 0 if report["status"] == PASS else 1


if __name__ == "__main__":
    raise SystemExit(main())
