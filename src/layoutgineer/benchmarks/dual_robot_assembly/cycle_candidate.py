"""Explicit serial task/parking candidate; historical candidate v1 is untouched."""
import copy
import hashlib
import json

from layoutgineer.benchmarks.dual_robot_assembly.candidate import TASKS, ROBOTS
from layoutgineer.benchmarks.dual_robot_assembly.domain import validate_case2_candidate

SCHEMA = 'case2_cycle_candidate_v2'


def fingerprint(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                     allow_nan=False).encode()).hexdigest()


def from_v1(candidate, actions):
    return {'schema': SCHEMA, 'layout': copy.deepcopy(candidate['layout']),
            'allocation': copy.deepcopy(candidate['allocation']),
            'schedule': {'mode': 'sequential_actions_v2', 'actions': copy.deepcopy(actions)}}


def validate(candidate, definition=None):
    """The list is an explicit topological order, including serial resource edges."""
    if not isinstance(candidate, dict) or set(candidate) != {'schema', 'layout', 'allocation', 'schedule'}:
        raise ValueError('cycle_candidate_keys')
    if candidate['schema'] != SCHEMA:
        raise ValueError('cycle_candidate_schema')
    candidate = json.loads(json.dumps(candidate, allow_nan=False))
    schedule = candidate['schedule']
    if set(schedule) != {'mode', 'actions'} or schedule['mode'] != 'sequential_actions_v2':
        raise ValueError('explicit_sequential_actions_required')
    actions, seen, tasks, previous = schedule['actions'], set(), [], None
    if not isinstance(actions, list) or not actions:
        raise ValueError('nonempty_action_list_required')
    for row in actions:
        kind = row.get('kind')
        required = {'id', 'kind', 'after', 'task'} if kind == 'task' else {'id', 'kind', 'after', 'robot', 'target'}
        if kind not in ('task', 'parking') or set(row) != required:
            raise ValueError('action_keys')
        if not isinstance(row['id'], str) or not row['id'] or row['id'] in seen:
            raise ValueError('unique_action_id_required')
        deps = row['after']
        if (not isinstance(deps, list) or any(not isinstance(d, str) for d in deps)
            or len(set(deps)) != len(deps) or not set(deps) <= seen
            or previous is not None and previous not in deps):
            raise ValueError('action_DAG_or_serial_precedence')
        if kind == 'task':
            if row['task'] not in TASKS or row['task'] in tasks:
                raise ValueError('unique_task_required')
            tasks.append(row['task'])
        elif row['robot'] not in ROBOTS or row['target'] != 'HOME':
            raise ValueError('parking_robot_HOME_required')
        seen.add(row['id']); previous = row['id']
    if set(tasks) != set(TASKS):
        raise ValueError('exactly_seven_tasks_required')
    # Reuse the unchanged layout/allocation/manifest DAG gate via a projection.
    projected = {'schema': 'case2_candidate_v1', 'layout': candidate['layout'],
        'allocation': candidate['allocation'], 'schedule': {'mode': 'synchronized_batches_v1',
        'waiting_state': 'HOME_open_empty', 'batches': [[task] for task in tasks]}}
    domain = validate_case2_candidate(projected, definition)
    if domain['in_domain'] is not True or not domain['validation_complete']:
        raise ValueError('candidate_domain_rejected:'+','.join(domain['failure_reasons']))
    return candidate, projected, domain
