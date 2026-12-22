"""Isolated single-task DIRECT diagnostic; the installed prefix is a precondition."""
import argparse
import copy
from dataclasses import asdict
import json
import hashlib
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src'))
from thesis.benchmarks.case2_evaluator import build_case2_batch_requests
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget, PyBulletSingleTaskBatchValidator


def isolated_request(candidate, task_id):
    candidate = copy.deepcopy(candidate)
    # Explicitly isolate nominal batch tasks; do not pretend concurrent validation.
    candidate['schedule']['batches'] = [[p] for batch in candidate['schedule']['batches'] for p in batch]
    return next(r for r in build_case2_batch_requests(candidate) if r['tasks'][0]['task_id'] == task_id)


def compare_recorded(evidence, recorded_task, recorded_release=None):
    rows = []
    for edge in evidence['segments']:
        matches = [r for r in recorded_task['explored_edges'] if all(r[k] == edge[k] for k in ('from', 'to'))
                   and all(r[k]['joint_solution'] == edge[k]['joint_solution'] for k in ('from_candidate', 'to_candidate'))]
        row = {'from': edge['from'], 'to': edge['to'], 'matching_recorded_edges': len(matches)}
        if matches:
            old = matches[0]
            row['same_sample_count'] = len(old['samples']) == len(edge['samples'])
            row['same_joints_TCP_and_decisions'] = row['same_sample_count'] and all(
                all(a[k] == b[k] for k in ('alpha', 'joints_rad', 'TCP_world', 'collision_free'))
                for a, b in zip(edge['samples'], old['samples']))
        if edge['to'] == 'place' and recorded_release:
            old_release = recorded_release['fallback_edge']
            same_branch = all(old_release[k]['joint_solution'] == edge[k]['joint_solution'] for k in ('from_candidate', 'to_candidate'))
            row['same_branch_as_release_diagnostic'] = same_branch
            row['same_release_policy_samples'] = same_branch and len(old_release['samples']) == len(edge['samples']) and all(
                all(a[k] == b[k] for k in ('alpha', 'joints_rad', 'TCP_world', 'collision_free'))
                for a, b in zip(edge['samples'], old_release['samples']))
            row['raw_baseline_difference'] = 'Original report stops on carried collision; exact-goal release uses a robot/FK gate and post-release CAD.'
        rows.append(row)
    events = [e['boundary_event'] for e in evidence['segments'] if e.get('boundary_event', {}).get('event') == 'deterministic_exact_goal_pose']
    release = {'status': 'not_reached'}
    if events:
        event = events[0]
        release = {'status': 'reached', 'executed': event['executed'], 'post_release_pass': event.get('post_release_pass')}
        if recorded_release:
            old = recorded_release['fallback_edge']['boundary_event']
            release['same_CAD_decisions_and_volumes'] = all(
                event['snapshot']['post_release_named_CAD'][pid]['decision'] == old['snapshot']['post_release_named_CAD'][pid]['decision']
                and event['snapshot']['post_release_named_CAD'][pid]['CAD']['intersection_volume_mm3'] == old['snapshot']['post_release_named_CAD'][pid]['CAD']['intersection_volume_mm3']
                for pid in ('P0', 'P1', 'P2'))
            release['same_goal_and_decision'] = all(event.get(k) == old.get(k) for k in
                ('executed', 'exact_manifest_goal_world_m', 'post_release_pass'))
    return {'segments': rows, 'release': release,
            'comparison_policy': 'Exact numerical comparison of recorded configurations, TCP, alpha and decisions; no collision tolerance change'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task', choices=['P'+str(i) for i in range(1, 8)], default='P1')
    parser.add_argument('--candidate', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--resume-report', type=Path, help='Reuse a validated local five-edge P3 prefix')
    parser.add_argument('--compare-recorded', action='store_true')
    parser.add_argument('--max-ik-trials', type=int, default=48)
    parser.add_argument('--max-trials-per-endpoint', type=int, default=8)
    parser.add_argument('--max-cad-verifications', type=int, default=16)
    parser.add_argument('--max-segments', type=int, default=3)
    parser.add_argument('--max-samples', type=int, default=512)
    parser.add_argument('--max-wall-time-s', type=float, default=30.)
    parser.add_argument('--progress-every-samples', type=int, default=32)
    parser.add_argument('--source-urdf', type=Path)
    parser.add_argument('--source-zip', type=Path)
    args = parser.parse_args()
    suffix = '_return_HOME_report.json' if args.resume_report else '_bounded_report.json'
    output = (args.output or ROOT / ('results/case2/single_task_adapter/' + args.task.lower() + suffix)).resolve()
    if args.resume_report and output == args.resume_report.resolve():
        parser.error('Continuation output must not overwrite its input checkpoint')
    if not output.is_relative_to(ROOT / 'results') or subprocess.run(['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        parser.error('Output must be a git-ignored path inside results/')
    budget = MotionBudget(**{key: getattr(args, key) for key in asdict(MotionBudget())})
    if args.candidate:
        candidate = json.loads(args.candidate.read_text(encoding='utf-8'))
    else:
        text = (ROOT / 'docs/case2/evaluator_contract_v1.md').read_text(encoding='utf-8')
        candidate = json.loads(re.search(r'```json\s*\n(.*?)\n```', text, re.S).group(1))
    # Run cheap validation before building an isolated physical request.
    from thesis.benchmarks.case2_domain import validate_case2_candidate
    domain = validate_case2_candidate(candidate)
    if domain['in_domain'] is not True or not domain['validation_complete']:
        parser.error('Candidate domain validation failed or is incomplete')
    request = isolated_request(domain['candidate'], args.task)
    request['domain_input_sha256'] = domain['input_sha256']
    print('Isolated task; installed prefix is assumed, not physically certified: ' + json.dumps(request['installed_before_batch']), flush=True)
    print('Budget: ' + json.dumps(asdict(budget), sort_keys=True), flush=True)
    adapter = PyBulletSingleTaskBatchValidator(budget=budget, source_urdf=args.source_urdf, source_zip=args.source_zip)
    checkpoint_bytes = args.resume_report.read_bytes() if args.resume_report else None
    checkpoint = json.loads(checkpoint_bytes) if checkpoint_bytes else None
    response = adapter.validate_batch(request, checkpoint=checkpoint)
    result = {'scope': 'isolated_single_task_with_explicit_installed_prefix', 'motion_feasible': False,
              'request': request, 'response': response}
    if checkpoint is not None:
        result['checkpoint_reference'] = {'path': str(args.resume_report.resolve()),
            'sha256': hashlib.sha256(checkpoint_bytes).hexdigest(),
            'unchanged': args.resume_report.read_bytes() == checkpoint_bytes}
        checked = response['tasks'][args.task]['evidence'].get('resume', {}).get('checked_input_sha256', {})
        result['protected_inputs_unchanged'] = bool(checked) and all(
            hashlib.sha256((ROOT / path).read_bytes()).hexdigest() == expected for path, expected in checked.items())
    if args.compare_recorded:
        recorded = json.loads((ROOT / 'results/case2/sampled_joint_path/p1_p3_candidate_report.json').read_text())
        old = next(t for t in recorded['tasks'] if t['part'] == args.task)
        release_path = ROOT / 'results/case2/sampled_joint_path/p3_exact_goal_release_edge_report.json'
        old_release = json.loads(release_path.read_text()) if args.task == 'P3' else None
        result['recorded_comparison'] = compare_recorded(response['tasks'][args.task]['evidence'], old, old_release)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf-8')
    print(json.dumps({'report': str(output), 'status': response['tasks'][args.task]['status'],
                      'comparison': result.get('recorded_comparison')}, sort_keys=True), flush=True)


if __name__ == '__main__':
    main()
