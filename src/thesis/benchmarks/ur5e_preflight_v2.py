"""Versioned P3/P6 necessary pre_grasp certificates; no IK or physics.

Reuse v1's exact bound and roundoff guards. Historical v1 remains untouched.
"""
import copy
import numpy as np
from thesis.benchmarks import case2_reachability_preflight_v1 as legacy
from thesis.benchmarks.case2_capability_frames_v1 import local_frames, planar_frame, sha, ROOT
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.kinematics.ur5e_analytic_ik import tcp_to_ee_link_transform

VERSION = 'case2_UR5e_P3_P6_pre_grasp_necessary_v2'
TASKS = ('P3', 'P6')
MODEL_PINS = dict(legacy.MODEL_PINS)
bound = legacy.bound
SCOPE = 'Necessary condition for the exact required pre_grasp TCP in the pinned rounded UR5e model; not collision, IK acceptance or cycle feasibility.'


def check_task(candidate, task):
    if task not in TASKS:
        raise ValueError('unsupported_preflight_task')
    if candidate.get('allocation', {}).get(task) != {'robot': 'UR5e', 'grasp_variant': 'nominal'}:
        raise ValueError('preflight_requires_nominal_UR5e:' + task)
    for path, digest in MODEL_PINS.items():
        if sha(ROOT / path) != digest:
            raise ValueError('preflight_model_version_changed:' + path)
    data = local_frames()
    row = next(t for t in data['tasks'] if t['task'] == task)
    local = np.asarray(row['waypoints']['pre_grasp']['T_parent_TCP'])
    source = 'source_' + task
    z = data['frame_Z_m']
    base = planar_frame(candidate['layout']['UR5e_base'], z['robot_base'])
    world = planar_frame(candidate['layout'][source], z['sources'][source]) @ local
    tcp = np.linalg.inv(base) @ world
    ee = tcp_to_ee_link_transform(tcp)
    numeric = bound(ee)
    cert = {'version': VERSION + ':task', 'candidate_sha256': fingerprint(candidate),
        'task': task, 'action': task, 'phase': 'pre_grasp', 'waypoint': 'pre_grasp',
        'scope': SCOPE, **numeric,
        'margin_mm': -1000 * numeric['excess_m'],
        'margin_definition': '1000*(available_length_m-required_length_lower_bound_m); negative is a length deficit. Shoulder discriminant is a separate condition.',
        'reason': 'UR5e_' + task + '_pre_grasp_necessary_reach_violation'
            if numeric['decision'] == 'certified_unreachable' else 'necessary_bound_not_excluding',
        'T_world_base': base.tolist(), 'T_world_TCP': world.tolist(),
        'T_base_TCP': tcp.tolist(), 'T_base_ee': ee.tolist(),
        'T_source_pre_grasp_TCP': local.tolist(),
        'parameters_m': {k: getattr(legacy, k) for k in ('D1','D4','D5','D6','A2','A3')},
        'input_sha256': {**data['input_sha256'], **MODEL_PINS,
            'src/thesis/benchmarks/case2_reachability_preflight_v1.py': sha(legacy.__file__),
            'src/thesis/benchmarks/ur5e_preflight_v2.py': sha(__file__)}}
    cert['certificate_sha256'] = fingerprint(cert)
    return cert


def check(candidate):
    # Fixed diagnostic order: both checked; first failing certificate P3 then P6.
    checks = [check_task(candidate, task) for task in TASKS]
    first = next((c for c in checks if c['decision'] == 'certified_unreachable'), None)
    cert = copy.deepcopy(first) if first else {'candidate_sha256': fingerprint(candidate),
        'decision': 'not_excluded', 'task': None, 'action': None, 'phase': 'pre_grasp',
        'waypoint': 'pre_grasp', 'reason': 'both_necessary_bounds_not_excluding', 'scope': SCOPE}
    cert.pop('certificate_sha256', None)
    cert.update(version=VERSION, checked_tasks=list(TASKS), checks=checks,
        selection_rule='first certified rejection in P3,P6; evaluate both regardless of schedule')
    cert['certificate_sha256'] = fingerprint(cert)
    return cert


def rejection(candidate, domain, report=None):
    if domain.get('in_domain') is not True or not domain.get('validation_complete'):
        return None
    certificate = check(candidate)
    if report is not None:
        report['reachability_preflight'] = certificate
    if certificate['decision'] != 'certified_unreachable':
        return None
    return {'candidate': candidate, 'candidate_sha256': fingerprint(candidate), 'domain': domain,
        'evaluation_status': 'reachability_rejected', 'simulation_complete': False,
        'validation_complete': True, 'motion_feasible': False, 'physical_validation_status': 'not_run',
        'makespan_s': None, 'cycle_time_s': None, 'M': None, 'J': None,
        'reachability_preflight': certificate, 'failure_reasons': [certificate['reason']],
        'first_failure': {'task': certificate['task'], 'action': certificate['task'],
            'phase': 'pre_grasp', 'waypoint': 'pre_grasp', 'reason': certificate['reason'],
            'status': 'reachability_rejected', 'certificate': certificate}}


def verify_certificate(certificate, candidate):
    if certificate != check(candidate):
        raise ValueError('reachability_certificate_integrity')
    return True


def contract():
    return {'version': VERSION, 'tasks': list(TASKS), 'waypoint': 'pre_grasp',
        'stage': 'after geometric domain, before physical search',
        'rejection_status': 'reachability_rejected', 'all_methods_identical': True,
        'replacement': False, 'numeric_policy': 'unchanged v1 exact-pose bound and roundoff guards',
        'source_sha256': sha(__file__), 'bound_source_sha256': sha(legacy.__file__)}
