"""Small deterministic domain-only readiness audit; physics imports are forbidden."""
import argparse
from collections import Counter
from contextlib import contextmanager
import copy
import hashlib
import importlib.abc
import json
import math
from pathlib import Path
import statistics
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))
NOMINAL = ROOT/'src/thesis/configs/case2_cycle_nominal_candidate_v2.json'
STRATA = ('source_P1_xy_20mm', 'all_resources_xy_20mm', 'all_resources_xy_yaw_20mm_5deg')
FORBIDDEN = ('pybullet', 'pybullet_data', 'cadquery', 'OCP', 'google',
    'thesis.benchmarks.case2_endpoint_ik', 'thesis.benchmarks.case2_cycle_actions',
    'thesis.benchmarks.case2_cycle_v2', 'thesis.benchmarks.case2_evaluator',
    'thesis.kinematics.ur5e_analytic_ik', 'thesis.optimization')


def forbidden_module(name):
    return any(name == p or name.startswith(p+'.') for p in FORBIDDEN) or 'pybullet' in name


@contextmanager
def domain_only_imports():
    loaded = [name for name in sys.modules if forbidden_module(name)]
    if loaded: raise RuntimeError('Fresh offline process required: '+','.join(loaded))
    class Guard(importlib.abc.MetaPathFinder):
        def find_spec(self, fullname, path=None, target=None):
            if forbidden_module(fullname):
                raise ImportError('Domain-only audit forbids '+fullname)
    guard = Guard(); sys.meta_path.insert(0, guard)
    try: yield
    finally: sys.meta_path.remove(guard)


def sample_candidates(nominal, seed=7, count=32):
    """Independent PCG64 stream per stratum; no repairs, filtering or retries."""
    if type(seed) is not int or not 0 <= seed < 2**64:
        raise ValueError('seed must be an unsigned 64-bit integer')
    if type(count) is not int or not 1 <= count <= 128:
        raise ValueError('small audit count must be in [1,128] per stratum')
    import numpy as np
    for group, name in enumerate(STRATA):
        rng = np.random.Generator(np.random.PCG64(np.random.SeedSequence([seed, group])))
        resources = ['source_P1'] if group == 0 else list(nominal['layout'])
        for index in range(count):
            candidate = copy.deepcopy(nominal)
            for resource in resources:
                pose = candidate['layout'][resource]
                pose['x'] += float(rng.uniform(-.02, .02))
                pose['y'] += float(rng.uniform(-.02, .02))
                if group == 2:
                    pose['yaw'] = (pose['yaw']+float(rng.uniform(-math.pi/36, math.pi/36))+math.pi) % (2*math.pi)-math.pi
            yield name, index, candidate


def time_stats(values):
    values = sorted(values)
    return {'count': len(values), 'total_s': sum(values), 'mean_s': statistics.mean(values),
        'median_s': statistics.median(values), 'min_s': values[0], 'max_s': values[-1]}


def scaled_costs(seconds, counts=(30,100)):
    if isinstance(seconds, bool) or not isinstance(seconds, (int,float)) or not math.isfinite(seconds) or seconds < 0:
        raise ValueError('finite nonnegative per-evaluation seconds required')
    if any(type(n) is not int or n <= 0 for n in counts):
        raise ValueError('positive integer evaluation counts required')
    return {str(n): {'seconds': seconds*n, 'minutes': seconds*n/60, 'hours': seconds*n/3600} for n in counts}


def origin_intervals(definition, nominal):
    """Necessary containment intervals at nominal yaw, before pair overlap gates."""
    from thesis.benchmarks.case2_domain import _world_corners
    from thesis.benchmarks.case2_candidate import PlanarPose
    xmin,xmax,ymin,ymax = definition.table_bounds
    output = {}
    for resource, boxes in definition.footprints:
        yaw = nominal['layout'][resource]['yaw']
        corners = [p for box in boxes for p in _world_corners(PlanarPose(0.,0.,yaw),box)]
        output[resource] = {'nominal_yaw_rad': yaw,
            'x_range_m': [xmin-min(p[0] for p in corners), xmax-max(p[0] for p in corners)],
            'y_range_m': [ymin-min(p[1] for p in corners), ymax-max(p[1] for p in corners)],
            'local_rectangles': [[b.x,b.y,b.length,b.width] for b in boxes]}
    return output


def audit(seed=7, count=32):
    started = time.perf_counter()
    with domain_only_imports():
        from thesis.benchmarks.case2_cycle_candidate import validate, fingerprint
        from thesis.benchmarks.case2_domain import load_case2_domain_definition
        nominal = json.loads(NOMINAL.read_text())
        definition = load_case2_domain_definition()
        if definition.pending_footprints:
            raise ValueError('Domain incomplete: '+','.join(definition.pending_footprints))
        validate(nominal, definition)
        startup = time.perf_counter()-started
        rows = []
        for name, index, candidate in sample_candidates(nominal, seed, count):
            begun = time.perf_counter()
            try:
                _, _, domain = validate(candidate, definition)
                passed, reasons = domain['in_domain'] is True and domain['validation_complete'], []
            except ValueError as exc:
                message = str(exc)
                if not message.startswith('candidate_domain_rejected:'): raise
                passed, reasons = False, message.split(':',1)[1].split(',')
            elapsed = time.perf_counter()-begun
            rows.append({'stratum': name, 'index': index, 'candidate': candidate,
                'candidate_sha256': fingerprint(candidate), 'in_domain': passed,
                'failure_reasons': sorted(set(reasons)), 'domain_wall_time_s': elapsed,
                'physical_validation_status': 'not_run'})
        groups = {}
        for name in STRATA:
            group = [r for r in rows if r['stratum'] == name]
            groups[name] = {'count': len(group), 'domain_pass': sum(r['in_domain'] for r in group),
                'failure_counts_nonexclusive': dict(Counter(reason for r in group for reason in r['failure_reasons'])),
                'timing': time_stats([r['domain_wall_time_s'] for r in group])}
        rejected = [r['domain_wall_time_s'] for r in rows if not r['in_domain']]
        accepted = [r['domain_wall_time_s'] for r in rows if r['in_domain']]
        # Known invalid control, measured separately: never part of pass rates.
        control = copy.deepcopy(nominal)
        control['layout']['source_P1']['x'] = definition.table_bounds[1]+1.
        control_times, control_reasons = [], []
        for _ in range(count):
            begun = time.perf_counter()
            try: validate(control, definition)
            except ValueError as exc:
                message = str(exc)
                if not message.startswith('candidate_domain_rejected:'): raise
                control_reasons.append(message.split(':',1)[1])
            else: raise AssertionError('Known outside-table control unexpectedly accepted')
            control_times.append(time.perf_counter()-begun)
        result = {'schema': 'case2_domain_only_readiness_audit_v1', 'seed': seed,
            'rng': 'numpy.PCG64(SeedSequence([seed,stratum_index]))', 'samples_per_stratum': count,
            'sample_count': len(rows), 'baseline_sha256': fingerprint(nominal),
            'domain_complete': True, 'table_bounds_m': definition.table_bounds,
            'origin_containment_intervals_at_nominal_yaw': origin_intervals(definition,nominal),
            'allowed_assignments': dict(definition.allowed_assignments), 'predecessors': dict(definition.predecessors),
            'startup_definition_and_baseline_s': startup, 'groups': groups,
            'domain_reject_timing': time_stats(rejected) if rejected else None,
            'domain_pass_timing': time_stats(accepted) if accepted else None,
            'outside_table_negative_control': {'candidate_sha256': fingerprint(control),
                'source_P1_x_m': control['layout']['source_P1']['x'], 'domain_pass': 0,
                'repetitions': count, 'failure_reasons': sorted(set(control_reasons)),
                'timing': time_stats(control_times), 'included_in_proposal_pass_rates': False},
            'rows': rows, 'input_sha256': dict(definition.input_sha256),
            'forbidden_modules_loaded': [n for n in sys.modules if forbidden_module(n)],
            'physical_evaluations': 0, 'IK_calls': 0, 'provider_calls': 0}
        result['input_sha256'][str(NOMINAL.relative_to(ROOT))] = hashlib.sha256(NOMINAL.read_bytes()).hexdigest()
    result['audit_wall_time_s'] = time.perf_counter()-started
    if result['forbidden_modules_loaded']: raise AssertionError('Offline import guard bypassed')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--count', type=int, default=32, help='proposals per stratum, at most 128')
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/readiness/domain_only_seed7_n32.json')
    args = parser.parse_args()
    output = args.output.resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results/case2'):
        raise ValueError('Fresh output under results/case2 required')
    result = audit(args.seed,args.count)
    result['implementation_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    result['implementation_commit'] = subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(result,sort_keys=True,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('rows','input_sha256','origin_containment_intervals_at_nominal_yaw')},indent=2))
