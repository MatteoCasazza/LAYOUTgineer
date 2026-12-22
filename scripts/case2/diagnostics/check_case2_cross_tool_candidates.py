"""DIRECT opt-in lateral Fanuc vacuum v2 candidate diagnostic."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))
from thesis.benchmarks.case2_cross_tool_candidates import run_candidate_check, FAIL


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fanuc-urdf", type=Path, default=Path.home()/"Downloads/fanuc_crx_10ia_l.urdf")
    parser.add_argument("--fanuc-visual-zip", type=Path, default=Path.home()/"Downloads/visual.zip")
    args = parser.parse_args()
    if not args.fanuc_urdf.is_file() or not args.fanuc_visual_zip.is_file():
        parser.error("Local original Fanuc inputs unavailable: provide --fanuc-urdf and --fanuc-visual-zip; original assets are not bundled")
    report = run_candidate_check(args.fanuc_urdf, args.fanuc_visual_zip)
    output = ROOT/"results/case2/cross_tool_grasp_candidates/cross_tool_candidate_report.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    print(report["status"])
    print("Part | face | source condition | source | assembly | first source collision | first assembly collision | overall")
    for row in report["variant_table"]:
        def describe(event):
            return "none" if event is None else "/".join(event["pair"])+" @ "+event["segment"]
        source_collision = describe(row["first_source_collision"])
        assembly_collision = describe(row["first_assembly_collision"])
        flag = " [previous seed]" if row["previous_seed_variant"] else ""
        print(" | ".join((row["part"],row["face"],row["source_condition"],row["source_status"].split()[-1],
                          row["assembly_status"].split()[-1],source_collision,assembly_collision,row["overall_status"].split()[-1]))+flag)
    for task in report["task_results"]:
        if task["diagnostic_source_support"] is not None:
            print("Temporary source support", task["variant_id"], json.dumps(task["diagnostic_source_support"]))
        if task["variant_id"] == "P6_X-_raised_diagnostic_support":
            print("P6 " + task["status"])
    print("Eligibility:",report["eligibility_conclusion"])
    print("Candidate only; v1, nominal frames, eligibility and allocation unchanged.")
    print("No arm IK/reachability, holding force, payload, dynamics, motion planning or full feasibility.")
    print("Report:",output)
    print("Cleanup:",report["cleanup"])
    return 1 if report["status"] == FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
