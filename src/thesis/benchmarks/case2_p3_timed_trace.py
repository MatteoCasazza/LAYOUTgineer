"""Clock verified P3 samples using the existing arm-only cycle-time model.

Tool events remain instantaneous diagnostic state changes. Their physical
actuation durations are unknown, so no total task time or makespan is supplied.
"""
import copy
import json
import math
import xml.etree.ElementTree as ET
from types import SimpleNamespace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def build_p3_timed_trace(report, timing_profile=None, max_samples=256):
    from thesis.evaluator.waypoint_motion_validator import (
        WaypointMotionValidator as Model, DEFAULT_MOVEJ_VELOCITY_RAD_S as velocity,
        DEFAULT_MOVEJ_ACCELERATION_RAD_S2 as acceleration)
    if timing_profile is not None:
        from thesis.benchmarks.case2_timing_profile import validate_timing_profile
        validation = validate_timing_profile(timing_profile)
        if not validation['validation_complete']:
            from thesis.benchmarks.case2_timed_batch_motion import IncompleteTiming
            raise IncompleteTiming('invalid_case2_timing_profile_v1')
        velocity = timing_profile['joint_motion']['UR5e']['velocity_rad_s']
        acceleration = timing_profile['joint_motion']['UR5e']['acceleration_rad_s2']
    e = report['response']['tasks']['P3']['evidence']
    if report['response']['tasks']['P3']['status'] != 'pass' or e['whole_task_segment_count'] != 7:
        raise ValueError('requires_verified_seven_segment_P3_task')
    edges = e['whole_task_selected_segments']
    model = SimpleNamespace(cycle_time_joint_velocity=velocity, cycle_time_joint_acceleration=acceleration)
    model.estimate_single_joint_motion_time = lambda d: Model.estimate_single_joint_motion_time(model, d)
    from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG as robot_config
    urdf = ROOT / robot_config.urdf_path
    finger_limits = {joint.attrib['name']: float(joint.find('limit').attrib['velocity'])
                     for joint in ET.parse(urdf).getroot().findall('joint') if joint.attrib.get('type') == 'prismatic'}
    clock, knots, segments = 0., [], []
    waypoints = [{'name': 'HOME_start', 'time_s': 0.,
                  'joints': edges[0]['from_candidate']['joint_solution'], 'expected_snapshot': edges[0]['samples'][0]}]
    for edge in edges:
        if not edge['segment_ok'] or not all(s['collision_free'] for s in edge['samples']):
            raise ValueError('unverified_source_segment')
        q0, q1 = edge['from_candidate']['joint_solution'], edge['to_candidate']['joint_solution']
        timing = Model.estimate_segment_motion_time(model, q0, q1)
        duration = timing['estimated_motion_time_s']
        distance = max(abs(a - b) for a, b in zip(q0, q1))
        ramp = min(velocity / acceleration, math.sqrt(distance / acceleration))
        ramp_distance = .5 * acceleration * ramp * ramp
        for sample in edge['samples']:
            alpha = sample['alpha']
            travelled = alpha * distance
            if alpha == 0: local = 0.
            elif alpha == 1: local = duration
            elif travelled <= ramp_distance: local = math.sqrt(2 * travelled / acceleration)
            elif travelled >= distance - ramp_distance: local = duration - math.sqrt(2 * (distance - travelled) / acceleration)
            else: local = ramp + (travelled - ramp_distance) / velocity
            row = {'time_s': clock + local, 'joints': list(sample['joints_rad'])}
            if knots and row['time_s'] == knots[-1]['time_s']:
                if row['joints'] != knots[-1]['joints']:
                    raise ValueError('source_joint_discontinuity')
            else:
                knots.append(row)
        segments.append({'from': edge['from'], 'to': edge['to'], 'start_time_s': clock,
                         'end_time_s': clock + duration, **timing})
        waypoints.append({'name': edge['to'], 'time_s': clock + duration, 'joints': q1,
                          'expected_snapshot': edge['samples'][-1]})
        clock += duration
    events = [{'time_s': next(w['time_s'] for w in waypoints if w['name'] == name), 'event': event}
              for name, event in [('grasp', 'grasp'), ('place', 'release')]]
    request = copy.deepcopy(report['request'])
    request['timed_motion'] = {'time_unit': 's',
        'timing_provenance': {'kind': 'synthetic', 'reference': 'WaypointMotionValidator arm-only triangular/trapezoidal cycle-time convention'},
        'missing_parameters': ['HandE_closing_duration_s', 'HandE_opening_duration_s'],
        'waiting_robots': {'Fanuc': {'state': 'HOME_open_empty'}},
        'sample_times_s': [k['time_s'] for k in knots],
        'trajectories': {'P3': {'interpolation': 'explicit_samples', 'waypoints': knots, 'events': events}}}
    trace = {'request': request, 'segments': segments, 'waypoint_expectations': waypoints,
        'source_event_snapshots': {
            'grasp': {'pre_events': edges[1]['samples'][-1], 'post_events': edges[2]['samples'][0]},
            'release': {'pre_events': edges[4]['boundary_event']['pre_release_carried_snapshot'],
                        'post_events': edges[4]['boundary_event']['snapshot']}},
        'arm_motion_duration_s': clock, 'physical_task_duration_s': None, 'makespan_s': None,
        'parameters': {'joint_velocity_rad_s': velocity, 'joint_acceleration_rad_s2': acceleration,
            'source': 'src/thesis/evaluator/waypoint_motion_validator.py',
            'kind': 'existing simulation/kinematic estimate, not measured UR5e performance',
            'time_law': 'synchronized scalar triangular/trapezoidal, stop at original waypoints; sampled positions unchanged',
            'tool_event_model': 'existing instantaneous resetJointState convention; no physical duration assumed',
            'HandE_closing_duration_s': None, 'HandE_opening_duration_s': None,
            'URDF_finger_velocity_limits_m_s': finger_limits, 'URDF_source': robot_config.urdf_path,
            'HandE_open_positions_m': list(robot_config.gripper_open_positions),
            'HandE_open_source': 'UR5E_HANDE_KITTING_CONFIG.gripper_open_positions',
            'HandE_grasp_positions_m': e['selected_task']['waypoints']['grasp']['tool_state_after']['finger_positions_m'],
            'HandE_grasp_source': 'materialized P3 task_frames v2 grasp.tool_state_after',
            'URDF_limit_use': 'upper bound only; not used as actuation command or stroke duration'}}
    if timing_profile is not None:
        from thesis.benchmarks.case2_timing_profile import apply_profile_dwells
        trace = apply_profile_dwells(trace, timing_profile, max_samples)
        trace['parameters']['source'] = 'case2_timing_profile_v1; exact values and fingerprint in timing_profile'
        trace['parameters']['formula_source'] = 'WaypointMotionValidator.estimate_segment_motion_time'
        trace['parameters']['kind'] = 'shared case2_timing_profile_v1 simulation assumptions, not hardware'
        trace['parameters']['HandE_closing_duration_s'] = timing_profile['tool_durations_s']['HandE_close']
        trace['parameters']['HandE_opening_duration_s'] = timing_profile['tool_durations_s']['HandE_open']
        trace['parameters']['tool_event_model'] = timing_profile['tool_effect']
    return trace


class RecordedP3CAD:
    """Read-only exact-pose lookup of prior booleans; a miss is unresolved."""
    metadata = {'authority': 'previously verified local P3 report; no new CAD operations'}
    def __init__(self, report):
        import numpy as np
        self.cache, self.requests, self.hits = {}, 0, 0
        def add(pid, moving, obstacle, audit):
            key = (pid, np.asarray(moving, dtype=np.float64).tobytes(), np.asarray(obstacle, dtype=np.float64).tobytes())
            self.cache[key] = copy.deepcopy(audit)
        for edge in report['response']['tasks']['P3']['evidence']['whole_task_selected_segments']:
            snapshots = list(edge['samples'])
            event = edge.get('boundary_event', {})
            snapshots += [event[k] for k in ('snapshot', 'pre_release_carried_snapshot') if k in event]
            for snapshot in snapshots:
                for pid in ('P0', 'P1', 'P2'):
                    row = snapshot.get('CAD_P3_' + pid + '_fallback')
                    if row:
                        add(pid, row['P3_world_m'], row[pid + '_world_m'], row['CAD'])
                for pid, row in snapshot.get('post_release_named_CAD', {}).items():
                    add(pid, row['P3_world_m'], row['predecessor_world_m'], row['CAD'])
    def verify_pair(self, pid, moving, obstacle):
        import numpy as np
        self.requests += 1
        key = (pid, np.asarray(moving, dtype=np.float64).tobytes(), np.asarray(obstacle, dtype=np.float64).tobytes())
        if key not in self.cache:
            return {'reliable': False, 'intersection_volume_mm3': None, 'error': 'pose_not_in_verified_CAD_cache'}
        self.hits += 1
        return copy.deepcopy(self.cache[key])


def validate_trace_source(report):
    from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
    from thesis.benchmarks.case2_task_continuation import validate_checkpoint
    e = report['response']['tasks']['P3']['evidence']
    reference = report['checkpoint_reference']
    source = Path(reference['path'])
    if digest(source) != reference['sha256']:
        raise ValueError('source_checkpoint_changed')
    checkpoint = json.loads(source.read_text())
    validate_checkpoint(checkpoint, report['request'], e['selected_task'], digest)
    if e['whole_task_selected_segments'][:5] != checkpoint['response']['tasks']['P3']['evidence']['segments']:
        raise ValueError('source_prefix_mismatch')
    for relative, expected in e['resume']['checked_input_sha256'].items():
        if digest(ROOT / relative) != expected:
            raise ValueError('source_input_changed:' + relative)


def audit_trace(trace, result):
    samples = result['temporal']['evidence']['samples']
    rows = []
    for waypoint in trace['waypoint_expectations']:
        candidates = [s for s in samples if s['time_s'] == waypoint['time_s'] and s['phase'] != 'post_events']
        if not candidates:
            rows.append({'name': waypoint['name'], 'verified': False, 'reason': 'not_reached'})
            continue
        actual = candidates[0]['result']['evidence']['tasks']['P3']
        expected = waypoint['expected_snapshot']
        rows.append({'name': waypoint['name'], 'time_s': waypoint['time_s'],
            'joints_exact': actual['actual_joints'] == waypoint['joints'],
            'TCP_exact': actual['TCP_world'] == expected['TCP_world'],
            'part_pose_exact': actual['part_world'] == expected['piece_state']['part_world_transform'],
            'HandE_exact': actual['measured_finger_positions_m'] == expected['piece_state']['tool_state']['finger_positions_m']})
    idle = [s['result']['evidence'].get('idle_robots', {}).get('Fanuc') for s in samples]
    checks = []
    source_edges = trace['source_event_snapshots']
    for sample in samples:
        if sample['phase'] not in ('pre_events', 'post_events'):
            continue
        key = ('grasp' if sample['time_s'] == trace['request']['timed_motion']['trajectories']['P3']['events'][0]['time_s'] else 'release')
        expected = source_edges[key][sample['phase']]
        actual = sample['result']['evidence']['tasks']['P3']
        checks.append({'event': key, 'phase': sample['phase'], 'time_s': sample['time_s'],
            'joints_exact': actual['actual_joints'] == expected['joints_rad'],
            'TCP_exact': actual['TCP_world'] == expected['TCP_world'],
            'part_pose_exact': actual['part_world'] == expected['piece_state']['part_world_transform'],
            'HandE_exact': actual['measured_finger_positions_m'] == expected['piece_state']['tool_state']['finger_positions_m']})
    return {'waypoints': rows, 'event_consistency': checks, 'Fanuc_HOME_entire_trace': bool(idle) and all(r and r['at_HOME'] for r in idle),
            'Fanuc_checked_sample_count': sum(bool(r) for r in idle),
            'events': [s for s in samples if s['phase'] in ('pre_events', 'post_events')]}
