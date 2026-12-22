"""Only reference P1 HOME-to-HOME, opt-in detours and bounded timed replay."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))

from thesis.benchmarks.case2_domain import validate_case2_candidate
from thesis.benchmarks.case2_evaluator import build_case2_batch_requests
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from thesis.benchmarks.case2_joint_detour import DetourBudget
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget, PyBulletSingleTaskBatchValidator
from thesis.benchmarks.case2_sampled_joint_path import CHAIN
from thesis.benchmarks.case2_single_task_evaluator import build_single_task_timed_trace, _temporal_replay
from thesis.benchmarks.case2_timed_batch_motion import TemporalCheckBudget
from thesis.benchmarks.case2_timing_profile import load_timing_profile
from diagnose_case2_base_variants import REFERENCE, load_reference


def run(output, budget, detour):
    output = Path(output).resolve()
    if (not output.is_relative_to(ROOT/'results') or output.exists()
        or subprocess.run(['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode):
        raise ValueError('A fresh ignored output in results/ is required')
    candidate, reference = load_reference()
    source = json.loads(REFERENCE.read_text(encoding='utf-8'))
    protected = {relative: digest(ROOT/relative) for relative in source['input_sha256']}
    if protected != source['input_sha256']:
        raise ValueError('Reference inputs changed')
    protected[REFERENCE.relative_to(ROOT).as_posix()] = digest(REFERENCE)
    domain = validate_case2_candidate(candidate)
    if domain['in_domain'] is not True or not domain['validation_complete']:
        raise ValueError('Reference candidate is outside domain')
    request = build_case2_batch_requests(domain['candidate'])[0]
    if [t['task_id'] for t in request['tasks']] != ['P1']:
        raise ValueError('Only P1 may be dispatched')
    request['domain_input_sha256'] = domain['input_sha256']
    request['execution_budget'] = asdict(budget)
    report = {'schema': 'case2_P1_detour_task_v1', 'scope': 'Only P1; no other task or layout campaign',
        'reference': reference, 'request': request, 'diagnostic_budget': asdict(budget),
        'detour_per_edge_budget': asdict(detour), 'input_sha256': protected,
        'experimental_defaults_unchanged': {'task_wall_s': 30., 'candidate_wall_s': 240.},
        'implementation_sha256': {relative: digest(ROOT/relative) for relative in (
            'src/thesis/benchmarks/case2_joint_detour.py',
            'src/thesis/benchmarks/case2_pybullet_batch_validator.py',
            'src/thesis/benchmarks/case2_single_task_evaluator.py',
            'scripts/case2/diagnostics/check_case2_p1_detour_task.py')}}
    begun = time.perf_counter()
    adapter = PyBulletSingleTaskBatchValidator(budget=budget, detour_budget=detour)
    report['response'] = adapter.validate_batch(request)
    task = report['response']['tasks']['P1']
    evidence = task['evidence']
    report['status'] = task['status']
    report['timed_replay'] = {'status': 'not_run', 'reason': 'search_not_completed'}
    if task['status'] == 'pass':
        samples_left = budget.max_samples-evidence['computation']['samples']
        wall_left = budget.max_wall_time_s-(time.perf_counter()-begun)
        if samples_left > 0 and wall_left > 0:
            trace = build_single_task_timed_trace(request, evidence, load_timing_profile(), samples_left)
            wall_left = budget.max_wall_time_s-(time.perf_counter()-begun)
            if wall_left > 0:
                replay_budget = TemporalCheckBudget(max_samples=samples_left, max_wall_time_s=wall_left, progress_every_samples=64)
                replay = _temporal_replay(trace, request, replay_budget, print)
                report['timed_trace'] = {k: trace[k] for k in ('request', 'segments', 'simulated_task_duration_s')}
                report['timed_replay'] = replay
                report['timed_replay_budget'] = asdict(replay_budget)
                complete = replay.get('temporal', {}).get('evidence', {}).get('task_states', {}).get('P1', {})
                report['status'] = ('pass' if replay.get('validation_complete') is True
                    and all(c['status'] == 'pass' for c in (replay['tasks']['P1'], replay['waits'], replay['temporal']))
                    and complete.get('completed') is True and complete.get('phase') == 'released' else 'timed_replay_failed')
            else:
                report['status'] = 'path_search_exhausted'
        else:
            report['status'] = 'path_search_exhausted'
            report['timed_replay']['reason'] = 'shared_budget_exhausted'
    report['edge_summary'] = []
    for a, b in zip(CHAIN, CHAIN[1:]):
        attempts = [edge for edge in evidence['segments'] if edge['from'] == a and edge['to'] == b]
        passed = [edge for edge in attempts if edge['segment_ok']]
        report['edge_summary'].append({'from': a, 'to': b,
            'status': 'pass' if passed else 'path_search_exhausted' if attempts else 'not_run',
            'attempts': len(attempts), 'passing_attempts': len(passed),
            'intermediate_counts': [len(edge['detour_search']['intermediate_points_rad']) for edge in passed],
            'search_stop_reasons': [edge['detour_search'].get('reason') for edge in attempts if not edge['segment_ok']]})
    report['protected_inputs_audit'] = {'unchanged': all(digest(ROOT/r) == sha for r, sha in protected.items())}
    if not report['protected_inputs_audit']['unchanged']:
        raise RuntimeError('Protected inputs changed')
    report['wall_time_s'] = time.perf_counter()-begun
    report['inventory_after'] = evidence['inventory_after'] if report['status'] == 'pass' else request['inventory_before_batch']
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'edges': report['edge_summary'],
                      'computation': evidence['computation'], 'report': str(output)}, indent=2), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--max-wall-time-s', type=float, required=True)
    parser.add_argument('--max-segments', type=int, required=True)
    parser.add_argument('--max-samples', type=int, required=True)
    args = parser.parse_args()
    run(args.output, MotionBudget(max_wall_time_s=args.max_wall_time_s, max_segments=args.max_segments,
        max_samples=args.max_samples, max_ik_trials=48, max_trials_per_endpoint=8, progress_every_samples=128),
        DetourBudget(seed=7, max_proposals=256, max_nodes=64, max_collision_checks=4096, max_wall_time_s=30.))
