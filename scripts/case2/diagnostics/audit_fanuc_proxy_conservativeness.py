"""Quantitative read-only audit of Fanuc proxy v1, without acceptance thresholds."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))
from thesis.benchmarks.case2_fanuc_proxy_conservativeness import audit, format_diagnostic


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-urdf", type=Path, default=Path.home() / "Downloads/fanuc_crx_10ia_l.urdf")
    parser.add_argument("--source-zip", type=Path, default=Path.home() / "Downloads/visual.zip")
    args = parser.parse_args()
    report = audit(args.source_urdf, args.source_zip)
    output = ROOT / "results/case2/fanuc_proxy_conservativeness_report.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(format_diagnostic(report))
    print(f"Report: {output}")
    return 0  # Audit completed; no geometric conservativeness acceptance verdict.


if __name__ == "__main__":
    raise SystemExit(main())
