"""Strict, immutable and JSON-serializable Case 2 candidate representation.

No scene, PyBullet, IK, evaluator or optimizer imports. Parsing checks shape;
case2_domain performs the cheap semantic/geometric checks separately.
"""
from dataclasses import dataclass
import hashlib
import json
import math

from thesis.experiments.industrial_kitting_visual_input import canonical_json_bytes

SCHEMA = 'case2_candidate_v1'
TASKS = tuple(f'P{i}' for i in range(1, 8))
BASES = ('UR5e_base', 'Fanuc_base')
RESOURCES = BASES + tuple('source_' + task for task in TASKS) + ('assembly_fixture',)
ROBOTS = ('UR5e', 'Fanuc')
BATCH_MODE = 'synchronized_batches_v1'
WAITING_STATE = 'HOME_open_empty'


class CandidateValidationError(ValueError):
    def __init__(self, code, path, **details):
        self.detail = {'code': code, 'path': path, **details}
        super().__init__(f'{code}: {path}')


def exact_keys(value, expected, path):
    if not isinstance(value, dict):
        raise CandidateValidationError('expected_object', path)
    if any(not isinstance(key, str) for key in value):
        raise CandidateValidationError('non_string_object_key', path)
    missing = sorted(set(expected) - value.keys())
    extra = sorted(value.keys() - set(expected))
    if missing or extra:
        raise CandidateValidationError('object_keys_mismatch', path, missing=missing, extra=extra)


@dataclass(frozen=True)
class PlanarPose:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class TaskAssignment:
    robot: str
    grasp_variant: str


@dataclass(frozen=True)
class Case2Candidate:
    """Construct through parse_case2_candidate; tuples prevent alias mutation."""
    layout: tuple
    allocation: tuple
    batches: tuple

    def to_dict(self):
        return {'schema': SCHEMA,
                'layout': {name: {'x': pose.x, 'y': pose.y, 'yaw': pose.yaw} for name, pose in self.layout},
                'allocation': {task: {'robot': assignment.robot, 'grasp_variant': assignment.grasp_variant}
                               for task, assignment in self.allocation},
                'schedule': {'mode': BATCH_MODE, 'waiting_state': WAITING_STATE,
                             'batches': [list(batch) for batch in self.batches]}}

    def to_json(self):
        return canonical_json_bytes(self.to_dict()).decode('utf-8')

    @property
    def sha256(self):
        return hashlib.sha256(self.to_json().encode('utf-8')).hexdigest()


def _json_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise CandidateValidationError('duplicate_json_key', '$', key=key)
        result[key] = value
    return result


def _reject_constant(value):
    raise CandidateValidationError('non_finite_json_number', '$', token=value)


def parse_case2_candidate(value):
    """Parse mapping/strict JSON into a canonical copy; never repairs poses.

    Batch order is significant. IDs inside a simultaneous batch are sorted,
    since their input order does not serialize the tasks. Semantic duplicates,
    occupancy and DAG validation belong to validate_case2_candidate.
    """
    if isinstance(value, Case2Candidate):
        value = value.to_dict()  # Validate even directly constructed instances.
    if isinstance(value, (str, bytes, bytearray)):
        try:
            value = json.loads(value, object_pairs_hook=_json_object, parse_constant=_reject_constant)
        except CandidateValidationError:
            raise
        except (ValueError, UnicodeDecodeError) as exc:
            raise CandidateValidationError('invalid_json', '$') from exc
    exact_keys(value, ('schema', 'layout', 'allocation', 'schedule'), '$')
    if value['schema'] != SCHEMA:
        raise CandidateValidationError('unsupported_candidate_schema', '$.schema')
    exact_keys(value['layout'], RESOURCES, '$.layout')
    layout = []
    for name in RESOURCES:
        pose = value['layout'][name]
        path = '$.layout.' + name
        exact_keys(pose, ('x', 'y', 'yaw'), path)
        coordinates = []
        for field in ('x', 'y', 'yaw'):
            number = pose[field]
            if isinstance(number, bool) or not isinstance(number, (int, float)):
                raise CandidateValidationError('pose_value_not_numeric', path + '.' + field)
            try:
                number = float(number)
            except OverflowError as exc:
                raise CandidateValidationError('pose_value_not_finite', path + '.' + field) from exc
            if not math.isfinite(number):
                raise CandidateValidationError('pose_value_not_finite', path + '.' + field)
            coordinates.append(number)
        layout.append((name, PlanarPose(*coordinates)))
    exact_keys(value['allocation'], TASKS, '$.allocation')
    allocation = []
    for task in TASKS:
        entry = value['allocation'][task]
        path = '$.allocation.' + task
        exact_keys(entry, ('robot', 'grasp_variant'), path)
        if not isinstance(entry['robot'], str) or entry['robot'] not in ROBOTS:
            raise CandidateValidationError('unknown_robot', path + '.robot')
        if not isinstance(entry['grasp_variant'], str):
            raise CandidateValidationError('expected_string', path + '.grasp_variant')
        allocation.append((task, TaskAssignment(entry['robot'], entry['grasp_variant'])))
    schedule = value['schedule']
    exact_keys(schedule, ('mode', 'waiting_state', 'batches'), '$.schedule')
    if schedule['mode'] != BATCH_MODE:
        raise CandidateValidationError('unsupported_schedule_mode', '$.schedule.mode')
    if schedule['waiting_state'] != WAITING_STATE:
        raise CandidateValidationError('unsupported_waiting_state', '$.schedule.waiting_state')
    if not isinstance(schedule['batches'], list):
        raise CandidateValidationError('expected_array', '$.schedule.batches')
    batches = []
    for index, batch in enumerate(schedule['batches']):
        path = f'$.schedule.batches[{index}]'
        if not isinstance(batch, list):
            raise CandidateValidationError('expected_array', path)
        for task in batch:
            if not isinstance(task, str) or task not in TASKS:
                raise CandidateValidationError('unknown_task', path)
        batches.append(tuple(sorted(batch)))
    return Case2Candidate(tuple(layout), tuple(allocation), tuple(batches))
