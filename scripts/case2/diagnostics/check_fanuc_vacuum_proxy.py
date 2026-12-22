"""DIRECT qualification of the local, versioned Fanuc + vacuum proxy."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))

from thesis.benchmarks.case2_fanuc_proxy_pybullet import (  # noqa: E402
    diagnose, digest, loaded_proxy, temporary_derivative,
)


def run(source_urdf, source_zip):
    before = [digest(source_urdf), digest(source_zip)]
    with temporary_derivative(source_urdf, source_zip) as (path, build):
        temporary_directory = path.parent
        with loaded_proxy(path) as state:
            client = state["client"]
            report = diagnose(state, build)
    import pybullet as p
    report["cleanup"] = {
        "temporary_directory_removed": not temporary_directory.exists(),
        "client_disconnected": not bool(p.isConnected(client)),
        "original_sources_unchanged": before == [digest(source_urdf), digest(source_zip)],
    }
    report["pybullet_api_version"] = p.getAPIVersion()
    report["passed"] = report["passed"] and all(report["cleanup"].values())
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-urdf", type=Path, default=Path.home() / "Downloads/fanuc_crx_10ia_l.urdf")
    parser.add_argument("--source-zip", type=Path, default=Path.home() / "Downloads/visual.zip")
    parser.add_argument("--report", type=Path, default=ROOT / "results/case2/fanuc_vacuum_proxy_report.json")
    args = parser.parse_args()
    report = run(args.source_urdf, args.source_zip)
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps({"passed": report["passed"], "proxy_version": report["proxy_version"],
                      "tcp": report["tcp"], "unexpected_self_collisions": report["self_collision"]["unexpected_pairs"],
                      "cleanup": report["cleanup"], "fidelity_limits": report["fidelity_limits"],
                      "report": str(args.report)}, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
