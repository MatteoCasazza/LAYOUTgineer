"""P3 verified path on the project arm-only clock, with Fanuc HOME throughout."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src'))
from thesis.benchmarks.case2_p3_timed_trace import build_p3_timed_trace, validate_trace_source, RecordedP3CAD, audit_trace
from thesis.benchmarks.case2_timed_batch_motion import TimedBatchMotionChecker, TemporalCheckBudget
from thesis.benchmarks.case2_timed_batch_pybullet import open_case2_timed_direct_scene
from thesis.benchmarks.case2_pybullet_batch_validator import _private


def run(source, budget, timing_profile=None):
    report = json.loads(source.read_text())
    validate_trace_source(report)
    from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
    parameters = [source, ROOT / 'src/thesis/evaluator/waypoint_motion_validator.py',
                  ROOT / 'src/thesis/configs/robot_config.py',
                  ROOT / 'src/thesis/models/robots/ur5e_hande/urdf/ur5e_hande_kitting.urdf']
    before = {str(path): digest(path) for path in parameters}
    if timing_profile is not None:
        from thesis.benchmarks.case2_timing_profile import validate_timing_profile
        validation = validate_timing_profile(timing_profile)
        if not validation['validation_complete']:
            invalid_request = dict(report['request'],timed_motion={'time_unit':'s','timing_profile':None})
            result = TimedBatchMotionChecker(progress=None).validate_batch(invalid_request)
            return {'response':result,'timing':{'arm_motion_duration_s':None,'timing_profile':validation},
                    'motion_feasible':False,'physical_task_duration_s':None,'makespan_s':None}
    try:
        trace = build_p3_timed_trace(report, timing_profile, budget.max_samples)
    except Exception as exc:
        from thesis.benchmarks.case2_timed_batch_motion import IncompleteTiming
        if not isinstance(exc, IncompleteTiming): raise
        invalid_request = dict(report['request'],timed_motion={'time_unit':'s','timing_profile':None})
        result = TimedBatchMotionChecker(progress=None).validate_batch(invalid_request)
        for check in [*result['tasks'].values(),result['waits'],result['temporal']]:
            check['evidence']['reason'] = str(exc)
        return {'response':result,'timing':{'arm_motion_duration_s':None,'timing_profile':validation},
                'motion_feasible':False,'physical_task_duration_s':None,'makespan_s':None}
    cached = RecordedP3CAD(report)
    mod = _private('_timed_P3_CAD', ROOT / 'scripts/case2/diagnostics/case2_p3_p0_cad_fallback.py')
    fallback = mod.P3AssemblyFallback(cached)
    factory = lambda request: open_case2_timed_direct_scene(request, part_fallback=fallback, goal_cad=cached)
    result = TimedBatchMotionChecker(factory, budget=budget).validate_batch(trace['request'])
    return {'scope': ('P3_versioned_simulation_timing_profile_Fanuc_HOME; no P4 path' if timing_profile is not None else 'P3_arm_only_simulation_clock_Fanuc_HOME; no P4 path'),
        'source_report': str(source), 'timing': {k: v for k, v in trace.items() if k not in ('request', 'waypoint_expectations', 'source_event_snapshots')},
        'request': trace['request'], 'response': result, 'audit': audit_trace(trace, result),
        'CAD': {'new_verifications': 0, 'requests': cached.requests, 'cache_hits': cached.hits},
        'parameter_and_source_sha256': before,
        'protected_inputs_unchanged': before == {str(path): digest(path) for path in parameters},
        'simulated_task_duration_s': trace.get('simulated_task_duration_s'),
        'motion_feasible': False, 'physical_task_duration_s': None, 'makespan_s': None}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=ROOT / 'results/case2/single_task_adapter/p3_return_HOME_report.json')
    parser.add_argument('--timing-profile', type=Path)
    parser.add_argument('--output', type=Path, default=None)
    parser.add_argument('--max-samples', type=int, default=200)
    parser.add_argument('--max-wall-time-s', type=float, default=30.)
    args = parser.parse_args()
    output = (args.output or ROOT / ('results/case2/timed_batch/p3_timing_profile_v1_report.json' if args.timing_profile else 'results/case2/timed_batch/p3_arm_clock_report.json')).resolve()
    if not output.is_relative_to(ROOT / 'results') or subprocess.run(['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        parser.error('Report must be ignored under results/')
    from thesis.benchmarks.case2_timing_profile import load_timing_profile
    timing_profile = load_timing_profile(args.timing_profile) if args.timing_profile else None
    result = run(args.source, TemporalCheckBudget(max_samples=args.max_samples, max_wall_time_s=args.max_wall_time_s, progress_every_samples=16),timing_profile)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf-8')
    print(json.dumps({'report': str(output), 'arm_motion_duration_s': result['timing']['arm_motion_duration_s'],
                      'status': result['response']['batch_status'], 'computation': result['response']['temporal']['evidence']['computation']}, sort_keys=True))


if __name__ == '__main__':
    main()
