"""DIRECT shared P6 source fixture candidate diagnostic."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/"src"))
from thesis.benchmarks.case2_p6_source_fixture import run_fixture_check


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fanuc-urdf",type=Path,default=Path.home()/"Downloads/fanuc_crx_10ia_l.urdf")
    parser.add_argument("--fanuc-visual-zip",type=Path,default=Path.home()/"Downloads/visual.zip")
    parser.add_argument("--scene-version",choices=("v1","v2"),default="v1")
    args = parser.parse_args()
    if not args.fanuc_urdf.is_file() or not args.fanuc_visual_zip.is_file():
        parser.error("Local Fanuc originals unavailable; supply --fanuc-urdf and --fanuc-visual-zip")
    report = run_fixture_check(args.fanuc_urdf,args.fanuc_visual_zip,args.scene_version)
    folder = "p6_source_fixture_v2" if args.scene_version == "v2" else "p6_source_fixture"
    out = ROOT/"results/case2"/folder/"p6_source_fixture_report.json"
    out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    print("P6 shared source fixture:",report["status"], "| scene",report["scene_version"], "| task spec",report["task_spec_version"])
    print("Support:",json.dumps(report["support_design"]))
    print("Initial fixture:",report["initial_fixture_check"]["status"])
    for name,result in report["tool_results"].items():
        print(name,result["status"])
        for segment in result["segments"]:
            print(segment["name"],segment["status"],"first collision:",segment["first_collision"])
    print("Changed frames:",[(f["tool"],f["frame"]) for f in report["changed_frames"]])
    print("Eligibility remains unvalidated; no arm feasibility or physical stability certification.")
    print("Report:",out)
    return 0 if report["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
