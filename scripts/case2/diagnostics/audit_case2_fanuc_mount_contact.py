"""Replay saved Fanuc L6/tool contacts without IK."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/"src"))
from thesis.benchmarks.case2_fanuc_mount_contact import replay_recorded_contacts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report",type=Path,default=ROOT/"results/case2/endpoint_ik/endpoint_ik_report.json")
    parser.add_argument("--fanuc-urdf",type=Path,default=Path.home()/"Downloads/fanuc_crx_10ia_l.urdf")
    parser.add_argument("--fanuc-visual-zip",type=Path,default=Path.home()/"Downloads/visual.zip")
    args = parser.parse_args()
    report = replay_recorded_contacts(args.report,args.fanuc_urdf,args.fanuc_visual_zip)
    out = ROOT/"results/case2/endpoint_ik/mount_contact_audit_report.json"
    out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    print("Replayed recorded configurations:",report["reviewed_configuration_count"],"| IK executed:",report["IK_executed"])
    print("All reviewed contacts prove mount-only:",report["all_reviewed_contacts_prove_mount_only"])
    for pid,endpoint in (("P1","pre_grasp"),("P2","grasp"),("P4","pre_grasp")):
        rows = [r for r in report["proofs"] if r["task"] == pid and r["endpoint"] == endpoint]
        print(pid,endpoint,"configurations",len(rows),"proven",sum(r["documented_mount_only"] for r in rows))
    print("Report:",out)
    return 0 if report["all_reviewed_contacts_prove_mount_only"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
