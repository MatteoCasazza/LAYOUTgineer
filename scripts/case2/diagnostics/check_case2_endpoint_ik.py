"""DIRECT Case 2 endpoint reachability diagnostic; no motion planner."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/"src"))
from thesis.benchmarks.case2_endpoint_ik import run_diagnostic


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fanuc-urdf",type=Path,default=Path.home()/"Downloads/fanuc_crx_10ia_l.urdf")
    parser.add_argument("--fanuc-visual-zip",type=Path,default=Path.home()/"Downloads/visual.zip")
    parser.add_argument("--smoke-only",action="store_true")
    parser.add_argument("--layout",choices=("side_by_side","opposite","diagonal"))
    args = parser.parse_args()
    try:
        report = run_diagnostic(args.fanuc_urdf,args.fanuc_visual_zip,"smoke" if args.smoke_only else "full",layouts=(args.layout,) if args.layout else None)
    except (ValueError,RuntimeError) as exc:
        parser.error(str(exc))
    filename = "smoke_report.json" if args.smoke_only else "endpoint_ik_report.json"
    if args.layout: filename = ("smoke_" if args.smoke_only else "endpoint_ik_")+args.layout+"_report.json"
    output = ROOT/"results/case2/endpoint_ik"/filename
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    print("Scene v2 | frames v2 |",report["Fanuc_tool_version"],"| proxy",report["Fanuc_proxy_version"])
    print("Smoke passed:",report["smoke_passed"])
    for row in report["smoke"]: print("SMOKE",row["robot"],row["task"],row["endpoint"],row["status"],row.get("error",""))
    for row in report["endpoints"]: print(row["layout"],row["robot"],row["task"],row["variant"],row["endpoint"],row["status"])
    print("Summary:",report["summary"])
    print("No solver result is proof of impossibility; endpoints do not certify connecting motion or motion feasibility.")
    print("Report:",output)
    return 0 if report["smoke_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
