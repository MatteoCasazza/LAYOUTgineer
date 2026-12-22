"""Run only evaluator -> bounded P1 batch adapter, with an ignored JSON report."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src'))
from thesis.benchmarks.case2_evaluator import evaluate_case2_candidate
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget, PyBulletP1BatchValidator


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--candidate', type=Path, help='Defaults to the nominal JSON example in the contract')
    parser.add_argument('--output', type=Path, default=ROOT / 'results/case2/p1_batch_adapter/bounded_report.json')
    parser.add_argument('--max-ik-trials', type=int, default=48)
    parser.add_argument('--max-trials-per-endpoint', type=int, default=8)
    parser.add_argument('--max-cad-verifications', type=int, default=32)
    parser.add_argument('--max-segments', type=int, default=1)
    parser.add_argument('--max-samples', type=int, default=256)
    parser.add_argument('--max-wall-time-s', type=float, default=20.)
    parser.add_argument('--progress-every-samples', type=int, default=16)
    parser.add_argument('--source-urdf', type=Path)
    parser.add_argument('--source-zip', type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    if not output.is_relative_to(ROOT / 'results') or subprocess.run(
            ['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        parser.error('Output must be a git-ignored path inside results/')
    budget = MotionBudget(**{key: getattr(args, key) for key in asdict(MotionBudget())})
    if args.candidate:
        candidate = json.loads(args.candidate.read_text(encoding='utf-8'))
    else:
        text = (ROOT / 'docs/case2/evaluator_contract_v1.md').read_text(encoding='utf-8')
        candidate = json.loads(re.search(r'```json\s*\n(.*?)\n```', text, re.S).group(1))
    print('Bounded first-batch diagnostic: ' + json.dumps(asdict(budget), sort_keys=True), flush=True)
    adapter = PyBulletP1BatchValidator(budget=budget, source_urdf=args.source_urdf,
                                      source_zip=args.source_zip, progress=lambda msg: print(msg, flush=True))
    result = evaluate_case2_candidate(candidate, motion_validator=adapter)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf-8')
    print(json.dumps({'report': str(output), 'motion_status': result['motion_validation_status'],
                      'motion_feasible': result['motion_feasible'], 'dispatched_batches': len(adapter.requests)}, sort_keys=True))


if __name__ == '__main__':
    main()
