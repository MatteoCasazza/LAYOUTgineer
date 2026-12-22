"""DIRECT full vacuum v2 tool source/assembly audit at unchanged Case 2 v2 frames."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/"src"))
from thesis.benchmarks.case2_vacuum_v2_source_audit import run_audit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fanuc-urdf",type=Path,default=Path.home()/"Downloads/fanuc_crx_10ia_l.urdf")
    parser.add_argument("--fanuc-visual-zip",type=Path,default=Path.home()/"Downloads/visual.zip")
    args = parser.parse_args()
    if not args.fanuc_urdf.is_file() or not args.fanuc_visual_zip.is_file():
        parser.error("Local original Fanuc assets missing; supply --fanuc-urdf and --fanuc-visual-zip")
    report = run_audit(args.fanuc_urdf,args.fanuc_visual_zip)
    output = ROOT/"results/case2/vacuum_v2_sources/vacuum_v2_source_audit_report.json"
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    print("Scene/task spec v2; full candidate vacuum tool diameter 12 mm; default v1 unchanged")
    print("Exact tool version:",report["tool_version"])
    print("Part | source | assembly | overall | first source collision | first assembly collision")
    for row in report["task_summary"]:
        print(row["part"],"|",row["source_status"],"|",row["assembly_status"],"|",row["overall_status"],"|",row["first_source_collision"],"|",row["first_assembly_collision"])
    print("Sampled geometric source/assembly audit:",report["status"])
    print("No suction holding, payload, dynamics, IK, arm reachability or motion feasibility validation; eligibility unchanged.")
    print("No continuous-path or source-to-assembly transfer certificate.")
    print("Report:",output)
    return 0 if report["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
