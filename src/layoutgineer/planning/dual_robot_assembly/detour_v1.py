"""Opt-in bounded joint RRT for Case 2 waypoint connections."""
import copy
from dataclasses import asdict, dataclass
import math
import time

import numpy as np

from layoutgineer.benchmarks import case2_sampled_joint_path as sampled


@dataclass(frozen=True)
class DetourBudget:
    seed: int = 7
    max_proposals: int = 1000
    max_nodes: int = 128  # Includes the fixed start; goal is a separate final edge.
    max_collision_checks: int = 20000  # Complete TaskScene.check calls, including boundaries.
    max_wall_time_s: float = 30.
    extension_rad: float = .5
    goal_bias: float = .2

    def __post_init__(self):
        if type(self.seed) is not int or not 0 <= self.seed < 2**64:
            raise ValueError('seed must be an integer in [0, 2**64)')
        for name in ('max_proposals', 'max_nodes', 'max_collision_checks'):
            if type(getattr(self, name)) is not int or getattr(self, name) <= 0:
                raise ValueError(name + ' must be a positive integer')
        for name in ('max_wall_time_s', 'extension_rad', 'goal_bias'):
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError(name + ' must be positive and finite')
        if self.goal_bias > 1:
            raise ValueError('goal_bias must be <= 1')


class _Stop(RuntimeError):
    pass


def search_joint_detour(world, start, end, attachment=None, *, budget=None,
                        max_step=sampled.MAX_JOINT_STEP_RAD, clock=time.perf_counter,
                        edge_validator=None, stop_exceptions=()):
    """Direct first, then deterministic seeded RRT, with fixed endpoint coordinates.

    Wall cap is cooperative: an in-flight collision operation may overrun it.
    Counts bound complete scene checks, not Bullet's internal pair queries.
    Determinism holds for the same seed/model and computational caps unless the
    wall cap intervenes. No continuous collision or physical feasibility claim.
    """
    validate = sampled.validate_edge if edge_validator is None else edge_validator
    stops = (_Stop,) + tuple(stop_exceptions)
    budget = DetourBudget() if budget is None else budget
    if not isinstance(budget, DetourBudget):
        raise TypeError('budget must be DetourBudget')
    start, end = copy.deepcopy(start), copy.deepcopy(end)
    q0, q1 = np.asarray(start['joint_solution'], float), np.asarray(end['joint_solution'], float)
    limits = np.asarray(world.limits, float)
    if (q0.ndim != 1 or q0.size == 0 or q1.shape != q0.shape or limits.shape != (q0.size, 2)
        or not all(np.all(np.isfinite(a)) for a in (q0, q1, limits))
        or np.any(limits[:, 0] >= limits[:, 1])):
        raise ValueError('Finite equal-size endpoints and finite ordered joint limits required')
    sampled.sample_intervals(q0, q1, max_step)
    begun = clock()
    phase = sampled.segment_phase(start['name'])
    report = {'schema': 'case2_single_edge_detour_v1', 'status': 'path_search_exhausted',
        'from_candidate': start, 'to_candidate': end, 'object_phase': phase,
        'T_TCP_part': None if attachment is None else np.asarray(attachment).tolist(),
        'budget': asdict(budget), 'sampling_step_rad': max_step,
        'algorithm': 'direct_then_seeded_joint_RRT_v1', 'rng': 'numpy.PCG64',
        'computation': {'proposals': 0, 'nodes': 1, 'collision_checks': 0},
        'attempted_edges': [], 'selected_edge_indices': [], 'intermediate_points_rad': [],
        'direct': None, 'first_collision_witness': None, 'last_checked_sample': None,
        'limitations': 'Sampled simulation only; exhaustion does not prove physical impossibility. Wall cap cooperative.'}
    stats = report['computation']

    def guard():
        if clock() - begun >= budget.max_wall_time_s:
            raise _Stop('max_wall_time_s')

    class CheckedWorld:
        def __getattr__(self, name):
            return getattr(world, name)

        def check(self, q, object_phase, allow_contact, attachment=None, closed=False):
            guard()
            if stats['collision_checks'] >= budget.max_collision_checks:
                raise _Stop('max_collision_checks')
            # Artificial vertices must not introduce grasp/release contact permissions.
            if object_phase == phase and self.calls <= self.intervals:
                allow_contact = (phase == 'carried'
                    or (start['name'] == 'pre_grasp' and self.final and self.calls == self.intervals)
                    or (start['name'] == 'place' and self.first and self.calls == 0))
            stats['collision_checks'] += 1
            snapshot = world.check(q, object_phase, allow_contact, attachment, closed)
            self.calls += 1
            compact = sampled.compact_sample(snapshot)
            report['last_checked_sample'] = compact
            if not snapshot['collision_free'] and report['first_collision_witness'] is None:
                report['first_collision_witness'] = compact
            self.observed.append(compact)
            guard()
            return snapshot

    checked = CheckedWorld()

    def edge(a, b, first=False, final=False):
        guard()
        checked.first, checked.final, checked.calls = first, final, 0
        checked.observed = []
        checked.intervals = sampled.sample_intervals(a, b, max_step)
        left = {**start, 'joint_solution': list(a)}
        right = {**end, 'joint_solution': list(b), 'name': end['name'] if final else 'joint_detour'}
        attempt = {'from_joints_rad': list(a), 'to_joints_rad': list(b),
                   'first_leg': first, 'final_leg': final}
        report['attempted_edges'].append(attempt)
        index = len(report['attempted_edges']) - 1
        try:
            row = validate(checked, left, right, attachment, max_step)
        except stops as exc:
            attempt.update(segment_ok=False, interrupted=True, stop_reason=str(exc), samples=checked.observed)
            raise
        attempt.update(row)
        return row['segment_ok'], index

    try:
        ok, direct_index = edge(q0, q1, first=True, final=True)
        report['direct'] = {'segment_ok': ok, 'edge_index': direct_index}
        if ok:
            report.update(status='pass', reason='direct_connection_passed', selected_edge_indices=[direct_index])
            return report
        if np.any(q0 < limits[:, 0]) or np.any(q0 > limits[:, 1]) or np.any(q1 < limits[:, 0]) or np.any(q1 > limits[:, 1]):
            raise _Stop('fixed_endpoint_outside_joint_limits')
        rng = np.random.Generator(np.random.PCG64(budget.seed))
        nodes, parents, incoming = [q0], [-1], [None]
        for _ in range(budget.max_proposals):
            guard()
            if len(nodes) >= budget.max_nodes:
                raise _Stop('max_nodes')
            stats['proposals'] += 1
            target = q1 if rng.random() < budget.goal_bias else rng.uniform(limits[:, 0], limits[:, 1])
            parent = min(range(len(nodes)), key=lambda i: (float(np.linalg.norm(nodes[i] - target)), i))
            delta = target - nodes[parent]
            distance = float(np.linalg.norm(delta))
            if distance < 1e-12:
                continue
            q = nodes[parent] + delta * min(1., budget.extension_rad / distance)
            # Do not introduce a goal vertex with intermediate contact semantics.
            if np.array_equal(q, q1):
                continue
            ok, incoming_index = edge(nodes[parent], q, first=parent == 0)
            if not ok:
                continue
            nodes.append(q); parents.append(parent); incoming.append(incoming_index)
            stats['nodes'] = len(nodes)
            ok, goal_index = edge(q, q1, final=True)
            if ok:
                cursor, path, indices = len(nodes)-1, [], [goal_index]
                while cursor != 0:
                    path.append(nodes[cursor].tolist()); indices.append(incoming[cursor]); cursor = parents[cursor]
                report.update(status='pass', reason='sampled_joint_detour_found',
                              intermediate_points_rad=path[::-1], selected_edge_indices=indices[::-1])
                return report
        raise _Stop('max_proposals')
    except stops as exc:
        report['reason'] = str(exc)
        report['task_budget_stop'] = not isinstance(exc, _Stop)
        return report
    finally:
        stats['wall_time_s'] = clock() - begun


def connection_row(result):
    """Keep the waypoint edge while exposing each checked linear leg for timing."""
    start, end = result['from_candidate'], result['to_candidate']
    attempts = result['attempted_edges']
    if result['status'] != 'pass':
        row = copy.deepcopy(attempts[0]) if attempts else {'samples': []}
        row.update(segment_ok=False, first_failed_sample=result['first_collision_witness'])
    else:
        selected = [copy.deepcopy(attempts[i]) for i in result['selected_edge_indices']]
        row = copy.deepcopy(selected[-1])
        if len(selected) > 1:
            total = sum(leg['interval_count'] for leg in selected)
            samples, offset = [], 0
            for index, leg in enumerate(selected):
                leg['from'] = start['name'] if index == 0 else 'joint_detour_' + str(index)
                leg['to'] = end['name'] if index == len(selected)-1 else 'joint_detour_' + str(index+1)
                leg['from_candidate']['name'], leg['to_candidate']['name'] = leg['from'], leg['to']
                for sample in leg['samples'][int(index > 0):]:
                    item = copy.deepcopy(sample)
                    item.update(leg_index=index, leg_alpha=sample['alpha'],
                                sample_index=offset+sample['sample_index'],
                                alpha=(offset+sample['sample_index'])/total)
                    samples.append(item)
                offset += leg['interval_count']
            row.update(samples=samples, interval_count=total,
                planned_sample_count_including_start=total+1,
                max_joint_step_rad=max(leg['max_joint_step_rad'] for leg in selected),
                sample_parameterization='piecewise_joint_linear; alpha is sample-index fraction',
                motion_segments=selected)
        row.update(segment_ok=True, first_failed_sample=None)
    row.update({'from': start['name'], 'to': end['name'], 'from_candidate': start,
                'to_candidate': end, 'detour_search': result})
    return row
