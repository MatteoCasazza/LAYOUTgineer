"""Case 2 requests and legacy interface orchestration.

Case2Evaluator connects bounded single-task search and timed replay. The free
function evaluate_case2_candidate remains the legacy interface-only entry point.
"""
import copy
import json
from typing import Protocol

from thesis.benchmarks.case2_candidate import ROBOTS, TASKS
from thesis.benchmarks.case2_domain import validate_case2_candidate

RELEASE_POLICY = 'deterministic_exact_goal_pose'
CHECK_STATUSES = ('pass', 'collision', 'path_search_exhausted', 'geometry_unresolved', 'not_run')
FAILURES = {
    'collision': ('motion_collision_detected', 'collision_witness'),
    'path_search_exhausted': ('path_search_exhausted', 'bounded_search_exhaustion'),
    'geometry_unresolved': ('geometry_unresolved', 'indeterminate_geometry'),
    'not_run': ('motion_checks_not_run', 'missing_validation'),
}


class BatchMotionValidator(Protocol):
    """Future motion adapter boundary, also usable by a fake in unit tests.

    validate_batch(request) returns strict finite JSON data:
      tasks: {task_id: {status: CHECK_STATUSES, evidence?: {...}}}
      waits: {status: CHECK_STATUSES, evidence?: {...}}
      temporal: {status: CHECK_STATUSES, evidence?: {...}}
    Every requested task and both global checks must be present. Collision
    requires nonempty evidence. A pass is an interface result, not a physical
    feasibility assertion. Requests contain the entire concurrent batch.
    """
    def validate_batch(self, request: dict) -> dict:
        ...


def build_case2_batch_requests(candidate):
    """Build task descriptors from an already validated canonical candidate.

    Resolving physical world transforms, joint paths and times is the future
    adapter's responsibility; this function does not build/load a simulator.
    """
    installed = ['P0']
    requests = []
    layout = candidate['layout']
    schedule = candidate['schedule']
    for index, batch in enumerate(schedule['batches']):
        tasks = []
        for task in batch:
            assignment = candidate['allocation'][task]
            robot = assignment['robot']
            tasks.append({'task_id': task, 'part': task, 'robot': robot,
                'grasp_variant': assignment['grasp_variant'],
                'base_resource': robot + '_base', 'base_pose': copy.deepcopy(layout[robot + '_base']),
                'source_resource': 'source_' + task, 'source_pose': copy.deepcopy(layout['source_' + task]),
                'fixture_resource': 'assembly_fixture', 'fixture_pose': copy.deepcopy(layout['assembly_fixture']),
                'start_state': schedule['waiting_state'], 'end_state': schedule['waiting_state']})
        active = {task['robot'] for task in tasks}
        requests.append({'schema': 'case2_motion_batch_request_v1', 'batch_index': index,
            'execution_mode': 'concurrent' if len(batch) > 1 else 'single',
            'tasks': tasks, 'layout': copy.deepcopy(layout),
            'waiting_state': schedule['waiting_state'],
            'idle_robots': [robot for robot in ROBOTS if robot not in active],
            'wait_for_batch_barrier': True, 'validate_early_finisher_waits': len(batch) > 1,
            'installed_before_batch': list(installed),
            'inventory_before_batch': {part: 'installed_goal' if part in installed else 'source'
                                       for part in ('P0', *TASKS)},
            'release_policy': RELEASE_POLICY,
            'required_checks': ['task_HOME_to_HOME_with_transport_and_release',
                                'idle_and_early_finisher_waits', 'synchronized_robot_tool_and_carried_part_collisions']})
        installed.extend(batch)
    return requests


def _checked_response(response, task_ids):
    # Round-trip makes all retained backend data independent and serializable.
    try:
        response = json.loads(json.dumps(response, allow_nan=False))
    except (ValueError, TypeError, OverflowError, RecursionError) as exc:
        raise ValueError('Motion response must be finite JSON data') from exc
    if not isinstance(response, dict) or not {'tasks', 'waits', 'temporal'} <= response.keys():
        raise ValueError('Missing tasks, waits or temporal checks')
    if not isinstance(response['tasks'], dict) or set(response['tasks']) != set(task_ids):
        raise ValueError('Motion response must cover exactly the requested tasks')
    for check in [*(response['tasks'][task] for task in task_ids), response['waits'], response['temporal']]:
        if not isinstance(check, dict) or not isinstance(check.get('status'), str) or check['status'] not in CHECK_STATUSES:
            raise ValueError('Unknown or missing motion check status')
        if check['status'] == 'collision' and (not isinstance(check.get('evidence'), dict) or not check['evidence']):
            raise ValueError('Collision status requires a witness in evidence')
    return response


def evaluate_case2_candidate(candidate, *, motion_validator=None, definition=None):
    """Domain gate, then deterministic concurrent-batch dispatch and early stop.

    Known domain rejections take precedence over incompleteness, retaining the
    validation_complete flag. Missing data without known rejection yields the
    distinct domain_incomplete status. Neither case invokes the motion adapter.

    This version deliberately never sets motion_feasible=True: no production
    physical adapter/final certificate is wired. Even all fake checks passing
    only exercises the interface, including waits and temporal-check reporting.
    """
    domain = validate_case2_candidate(candidate, definition)
    canonical = domain['candidate']
    task_rows = []
    if canonical is not None:
        positions = {}
        for batch_index, batch in enumerate(canonical['schedule']['batches']):
            for task in batch:
                positions.setdefault(task, batch_index)
        ordered = list(positions) + [task for task in TASKS if task not in positions]
        for task in ordered:
            task_rows.append({'task_id': task, 'batch_index': positions.get(task),
                **canonical['allocation'][task], 'status': 'not_run', 'blocked_by': None})
    result = {'schema': 'case2_evaluation_v1', 'implementation_scope': 'orchestration_only',
        'candidate': canonical, 'candidate_sha256': domain['candidate_sha256'],
        'in_domain': domain['in_domain'], 'validation_complete': domain['validation_complete'],
        'domain_result': domain, 'evaluation_status': 'not_established',
        'motion_feasible': False, 'physical_validation_status': 'not_connected',
        'motion_validation_status': 'not_run', 'failure_reasons': list(domain['failure_reasons']),
        'failure_details': [{'stage': 'domain', **copy.deepcopy(detail)} for detail in domain['failure_details']],
        'task_count': len(TASKS), 'task_results': task_rows, 'batch_results': [],
        'waypoint_results': [], 'segment_results': [], 'temporal_results': [],
        'makespan_s': None, 'cycle_time_s': None, 'workcell_area_m2': None,
        'workcell_bbox': None, 'task_durations_s': None, 'robot_timing': None, 'schedule_result': None, 'objective': None, 'ranking_key': None, 'T_hat': None, 'A_hat': None,
        'computation': {'batch_validator_calls': 0},
        'inventory': {p: 'installed_goal' if p == 'P0' else 'source' for p in ('P0', *TASKS)},
        'inventory_transitions': [],
        'versions': {'candidate': 'case2_candidate_v1', 'motion_request': 'case2_motion_batch_request_v1',
                     'release_policy': RELEASE_POLICY, 'domain_input_sha256': copy.deepcopy(domain['input_sha256'])},
        'validation_scope': 'Injected batch-interface results only. No physical adapter or final all-task/wait certificate; metrics not computed.'}

    def reject(code, **details):
        if code not in result['failure_reasons']:
            result['failure_reasons'].append(code)
        result['failure_details'].append({'code': code, **details})
        for row in result['task_results']:
            if row['status'] == 'not_run' and row['blocked_by'] is None:
                row['blocked_by'] = code

    if domain['in_domain'] is False:
        result['evaluation_status'] = 'domain_rejected'
        for row in task_rows:
            row['blocked_by'] = 'domain_rejected'
        return result
    if domain['status'] == 'configuration_error':
        result['evaluation_status'] = 'configuration_error'
        return result
    if not domain['validation_complete'] or domain['in_domain'] is not True:
        result['evaluation_status'] = 'domain_incomplete'
        reject('domain_validation_incomplete', stage='domain', deferred_checks=copy.deepcopy(domain['deferred_checks']))
        return result
    from thesis.benchmarks.case2_reachability_preflight_v1 import rejection
    blocked = rejection(canonical, domain, result)
    if blocked is not None:
        result.update(blocked)
        return result
    if motion_validator is None:
        result['motion_validation_status'] = 'not_connected'
        reject('motion_validator_not_connected', stage='motion')
        return result
    if not callable(getattr(motion_validator, 'validate_batch', None)):
        result['evaluation_status'] = 'configuration_error'
        reject('invalid_motion_validator_interface', stage='motion')
        return result
    requests = build_case2_batch_requests(canonical)
    lookup = {(row['batch_index'], row['task_id']): row for row in task_rows}
    for request in requests:
        request['inventory_before_batch'] = copy.deepcopy(result['inventory'])
        request['installed_before_batch'] = [p for p, state in result['inventory'].items() if state == 'installed_goal']
        batch_index = request['batch_index']
        task_ids = [task['task_id'] for task in request['tasks']]
        request['domain_input_sha256'] = copy.deepcopy(domain['input_sha256'])
        result['computation']['batch_validator_calls'] += 1
        try:
            raw_response = motion_validator.validate_batch(copy.deepcopy(request))
        except Exception as exc:
            result['motion_validation_status'] = 'validator_error'
            reject('motion_validator_error', stage='motion', batch_index=batch_index,
                   error_type=type(exc).__name__, message=str(exc))
            return result
        try:
            response = _checked_response(raw_response, task_ids)
        except ValueError as exc:
            result['motion_validation_status'] = 'invalid_response'
            reject('invalid_motion_validation_result', stage='motion', batch_index=batch_index, message=str(exc))
            return result
        result['batch_results'].append({'batch_index': batch_index, 'request': request, 'response': response})
        result['temporal_results'].append({'batch_index': batch_index, **copy.deepcopy(response['temporal'])})
        checks = []
        for task in task_ids:
            report = response['tasks'][task]
            lookup[batch_index, task].update(status=report['status'], validation=copy.deepcopy(report))
            checks.append(('task', task, report))
        checks.extend([('waits', None, response['waits']), ('temporal', None, response['temporal'])])
        failed = [(scope, task, check) for scope, task, check in checks if check['status'] != 'pass']
        if failed:
            # Collision witnesses remain distinct from absence of a path within
            # budget or unreliable geometry. All failures of this batch survive.
            for scope, task, check in failed:
                code, evidence_kind = FAILURES[check['status']]
                reject(code, stage='motion', batch_index=batch_index, task_id=task, scope=scope,
                       evidence_kind=evidence_kind, evidence=copy.deepcopy(check.get('evidence')))
            priority = {'collision': 0, 'path_search_exhausted': 1, 'geometry_unresolved': 2, 'not_run': 3}
            result['motion_validation_status'] = min((check['status'] for _, _, check in failed), key=priority.get)
            return result
        before = copy.deepcopy(result['inventory'])
        for task in task_ids:
            result['inventory'][task] = 'installed_goal'
        result['inventory_transitions'].append({'batch_index': batch_index,
            'before': before, 'after': copy.deepcopy(result['inventory'])})
    result['motion_validation_status'] = 'interface_checks_passed'
    reject('physical_validation_not_certified', stage='physical',
           message='All injected batch checks passed; physical adapter and final certificate are not connected in this version.')
    return result


class Case2Evaluator:
    """Sequential search + timed DIRECT replay; legacy interface function above."""
    def __init__(self, *, motion_validator=None, temporal_validator=None, definition=None,
                 task_budget=None, candidate_budget=None, timing_profile=None, progress=print,
                 variant='case2_v1', cycle_backend=None, seed=7, trajectory_reference=None,
                 planning_policy=None, checkpoint_path=None, resume=False, stop_requested=None,
                 stop_after_edge=None, checkpoint_format=None):
        if variant not in ('case2_v1', 'case2_cycle_v2'):
            raise ValueError('Unknown Case 2 evaluator variant')
        if variant == 'case2_cycle_v2' and (motion_validator is not None or temporal_validator is not None):
            raise ValueError('case2_cycle_v2 requires its persistent cycle_backend, not v1 validators')
        if variant == 'case2_v1' and cycle_backend is not None:
            raise ValueError('cycle_backend requires explicit case2_cycle_v2')
        if trajectory_reference is not None and variant != 'case2_cycle_v2':
            raise ValueError('trajectory_reference requires explicit case2_cycle_v2')
        self.trajectory_reference = trajectory_reference
        self.cycle_options = dict(planning_policy=planning_policy, checkpoint_path=checkpoint_path,
            resume=resume, stop_requested=stop_requested, stop_after_edge=stop_after_edge,
            checkpoint_format=checkpoint_format)
        if variant != 'case2_cycle_v2' and any(v is not None and v is not False for v in self.cycle_options.values()):
            raise ValueError('Cycle planning/checkpoint options require case2_cycle_v2')
        self.variant, self.cycle_backend, self.seed = variant, cycle_backend, seed
        self.options = dict(motion_validator=motion_validator, temporal_validator=temporal_validator,
            definition=definition, task_budget=task_budget, candidate_budget=candidate_budget,
            timing_profile=timing_profile, progress=progress)

    def evaluate(self, candidate):
        if self.variant == 'case2_cycle_v2':
            if isinstance(candidate, dict) and candidate.get('schema') == 'case2_cycle_candidate_v2':
                from thesis.benchmarks.case2_cycle_actions import evaluate_actions
                return evaluate_actions(candidate, cycle_backend=self.cycle_backend, seed=self.seed,
                    trajectory_reference=self.trajectory_reference, **self.cycle_options, **self.options)
            if any(v is not None and v is not False for v in self.cycle_options.values()):
                raise ValueError('Planning policy and checkpoint resume require explicit action candidate')
            if self.trajectory_reference is not None:
                raise ValueError('trajectory_reference requires explicit action candidate')
            from thesis.benchmarks.case2_cycle_v2 import evaluate_cycle_v2
            return evaluate_cycle_v2(candidate, cycle_backend=self.cycle_backend, seed=self.seed, **self.options)
        from thesis.benchmarks.case2_single_task_evaluator import evaluate_single_task_candidate
        return evaluate_single_task_candidate(candidate, **self.options)
