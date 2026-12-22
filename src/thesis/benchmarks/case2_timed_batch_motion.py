"""Two-task sampled temporal checker. No IK, search, speed or duration inference.

Scene factories own isolated DIRECT resources. Missing timing never opens one.
The physical validity/provenance of supplied timestamps is a caller obligation;
Unversioned synthetic timing is diagnostic only; an explicit shared simulation
profile may complete the sampled simulation check, never hardware certification.
"""
import bisect
import copy
from dataclasses import asdict, dataclass
import json
import math
import time


@dataclass(frozen=True)
class TemporalCheckBudget:
    max_samples: int = 256
    max_wall_time_s: float = 20.
    progress_every_samples: int = 16

    def __post_init__(self):
        for name in ('max_samples', 'progress_every_samples'):
            if type(getattr(self, name)) is not int or getattr(self, name) <= 0:
                raise ValueError(name + ' must be a positive integer')
        if (isinstance(self.max_wall_time_s, bool) or not isinstance(self.max_wall_time_s, (int, float))
            or not math.isfinite(self.max_wall_time_s) or self.max_wall_time_s <= 0):
            raise ValueError('max_wall_time_s must be positive and finite')


class IncompleteTiming(ValueError):
    pass


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def parse_timed_batch(request):
    # Finite JSON round-trip also isolates mutable caller data.
    try:
        request = json.loads(json.dumps(request, allow_nan=False))
    except (TypeError, ValueError) as exc:
        raise IncompleteTiming('non_finite_or_non_serializable_input') from exc
    tasks = request.get('tasks', [])
    if (not isinstance(tasks, list) or not tasks or
        any(not isinstance(t, dict) or not {'task_id', 'part', 'robot'} <= t.keys() for t in tasks)):
        raise IncompleteTiming('unsupported_timed_request')
    robots = {t['robot'] for t in tasks}
    dual = (len(tasks) == 2 and request.get('execution_mode') == 'concurrent' and robots == {'UR5e', 'Fanuc'})
    solo = (len(tasks) == 1 and request.get('execution_mode') == 'single' and robots <= {'UR5e', 'Fanuc'}
            and request.get('idle_robots') == [r for r in ('UR5e', 'Fanuc') if r not in robots])
    if (request.get('schema') != 'case2_motion_batch_request_v1' or not (dual or solo)
        or len({t['task_id'] for t in tasks}) != len(tasks)
        or any(t['task_id'] != t['part'] for t in tasks)
        or request.get('waiting_state') != 'HOME_open_empty'
        or request.get('release_policy') != 'deterministic_exact_goal_pose'):
        raise IncompleteTiming('unsupported_timed_request')
    inventory = request.get('inventory_before_batch', {})
    if not isinstance(inventory, dict) or any(inventory.get(t['part']) != 'source' for t in tasks):
        raise IncompleteTiming('task_piece_not_at_source')
    motion = request.get('timed_motion')
    if not isinstance(motion, dict) or motion.get('time_unit') != 's':
        raise IncompleteTiming('explicit_seconds_and_trajectories_required')
    profile_check = None
    if 'timing_profile' in motion:
        from thesis.benchmarks.case2_timing_profile import validate_timing_profile
        profile_check = validate_timing_profile(motion['timing_profile'])
        if not profile_check['validation_complete']:
            raise IncompleteTiming('invalid_case2_timing_profile_v1')
        if motion.get('timing_profile_sha256') != profile_check['sha256']:
            raise IncompleteTiming('timing_profile_sha256_mismatch')
    if solo and motion.get('waiting_robots') != {r: {'state': 'HOME_open_empty'} for r in request['idle_robots']}:
        raise IncompleteTiming('explicit_idle_HOME_state_required')
    timing = motion.get('timing_provenance', {})
    if not isinstance(timing, dict) or timing.get('kind') not in ('physical', 'synthetic', 'simulation_profile') or not isinstance(timing.get('reference'), str) or not timing['reference'].strip():
        raise IncompleteTiming('timing_provenance_required')
    if timing['kind'] == 'simulation_profile' and (profile_check is None or motion.get('missing_parameters')):
        raise IncompleteTiming('complete_simulation_timing_profile_required')
    if timing['kind'] == 'physical' and motion.get('missing_parameters'):
        raise IncompleteTiming('missing_required_timing_parameters')
    profiles = motion.get('trajectories', {})
    if not isinstance(profiles, dict) or set(profiles) != {t['task_id'] for t in tasks}:
        raise IncompleteTiming('exact_two_trajectories_required')
    grid = motion.get('sample_times_s')
    if (not isinstance(grid, list) or not grid or any(not _number(t) or t < 0 for t in grid)
        or any(b <= a for a, b in zip(grid, grid[1:]))):
        raise IncompleteTiming('explicit_increasing_sample_times_required')
    times = set(grid)
    for task in tasks:
        profile = profiles[task['task_id']]
        if not isinstance(profile, dict):
            raise IncompleteTiming('explicit_linear_joint_profile_required')
        knots = profile.get('waypoints', [])
        if profile.get('interpolation') not in ('linear_joint', 'explicit_samples') or not isinstance(knots, list) or len(knots) < 2 or any(not isinstance(k, dict) for k in knots):
            raise IncompleteTiming('explicit_linear_joint_profile_required')
        ts = [k.get('time_s') for k in knots]
        qs = [k.get('joints') for k in knots]
        if (any(not _number(t) for t in ts) or ts[0] != 0
            or any(b <= a for a, b in zip(ts, ts[1:]))
            or any(not isinstance(q, list) or not q or any(not _number(x) for x in q) for q in qs)
            or any(len(q) != len(qs[0]) for q in qs)):
            raise IncompleteTiming('invalid_joint_profile_or_timestamps')
        events = profile.get('events', [])
        if (not isinstance(events, list) or any(not isinstance(e, dict) for e in events)
            or [e.get('event') for e in events] != ['grasp', 'release']
            or any(not _number(e.get('time_s')) for e in events)
            or not 0 <= events[0]['time_s'] < events[1]['time_s'] <= ts[-1]):
            raise IncompleteTiming('ordered_explicit_grasp_release_required')
        times.update(ts)
        times.update(e['time_s'] for e in events)
    if timing['kind'] == 'simulation_profile':
        from thesis.benchmarks.case2_timing_profile import tool_duration
        clock_profile = profile_check['profile']
        for task in tasks:
            path = profiles[task['task_id']]
            for event in path['events']:
                duration = event.get('duration_s')
                if not _number(duration) or duration <= 0 or duration != tool_duration(clock_profile, task['robot'], event['event']) or event.get('effect_at') != 'start':
                    raise IncompleteTiming('tool_duration_missing_or_profile_mismatch')
                end = event['time_s'] + duration
                if end > path['waypoints'][-1]['time_s']:
                    raise IncompleteTiming('tool_dwell_exceeds_task')
                ratio = duration / clock_profile['max_dwell_sample_dt_s']
                if not math.isfinite(ratio) or math.ceil(ratio) > len(times):
                    raise IncompleteTiming('dwell_sampling_incomplete')
                n = math.ceil(ratio)
                if any(event['time_s']+duration*i/n not in times for i in range(n+1)):
                    raise IncompleteTiming('dwell_sampling_incomplete')
                hold_q = joints_at(path,event['time_s'])
                if any(joints_at(path,t) != hold_q for t in times if event['time_s'] <= t <= end):
                    raise IncompleteTiming('moving_during_tool_dwell')
            if path['events'][0]['time_s'] + path['events'][0]['duration_s'] > path['events'][1]['time_s']:
                raise IncompleteTiming('overlapping_tool_dwells')
    horizon = max(p['waypoints'][-1]['time_s'] for p in profiles.values())
    if grid[0] != 0 or grid[-1] != horizon:
        raise IncompleteTiming('sample_grid_must_cover_supplied_batch_horizon')
    return request, profiles, sorted(times), timing['kind'] in ('physical', 'simulation_profile')


def joints_at(profile, t):
    knots = profile['waypoints']
    ts = [row['time_s'] for row in knots]
    index = bisect.bisect_right(ts, t) - 1
    if index >= len(knots) - 1 or t == ts[index]:
        return list(knots[index]['joints'])
    if profile['interpolation'] == 'explicit_samples':
        if knots[index]['joints'] == knots[index+1]['joints']:
            return list(knots[index]['joints'])
        raise IncompleteTiming('no_explicit_joint_sample_for_time')
    alpha = (t - ts[index]) / (ts[index + 1] - ts[index])
    return [(1 - alpha) * a + alpha * b for a, b in zip(knots[index]['joints'], knots[index + 1]['joints'])]


class TimedBatchMotionChecker:
    """BatchMotionValidator boundary for supplied trajectories, not a planner.

    scene_factory(request) is a context manager with home(robot), apply(states),
    grasp_attachment(task_id), check(states, releasing, grasping).
    check returns {status: pass|collision|geometry_unresolved, evidence: {...}};
    collision requires at least one negative-distance/positive-volume witness.
    """
    def __init__(self, scene_factory=None, *, budget=None, progress=print):
        if scene_factory is None:
            def scene_factory(request):
                from thesis.benchmarks.case2_timed_batch_pybullet import open_case2_timed_direct_scene
                return open_case2_timed_direct_scene(request)
        self.scene_factory = scene_factory
        self.budget = budget if budget is not None else TemporalCheckBudget()
        if not isinstance(self.budget, TemporalCheckBudget):
            raise TypeError('budget must be TemporalCheckBudget')
        self.progress = (lambda s: print(s, flush=True)) if progress is print else progress

    def validate_batch(self, request):
        started = time.perf_counter()
        original_inventory = copy.deepcopy(request.get('inventory_before_batch', {}))
        evidence = {'schema': 'case2_timed_batch_checks_v1', 'budget': asdict(self.budget),
            'inventory_before': original_inventory, 'inventory_after': copy.deepcopy(original_inventory),
            'inventory_update_count': 0, 'inventory_transitions': [], 'samples': [],
            'computation': {'samples': 0, 'temporal_instants': 0},
            'task_states': {}, 'motion_feasible': False, 'makespan_s': None,
            'continuous_clearance_certified': False, 'timing_authority': 'caller_supplied; no physical timing inference'}
        status, reason, timing_defined = 'incomplete', 'not_run', False
        states = {}
        dwell_references = {}

        def emit(message):
            if self.progress is not None:
                self.progress(message)

        def guard():
            if evidence['computation']['samples'] >= self.budget.max_samples:
                raise IncompleteTiming('max_samples')
            if time.perf_counter() - started >= self.budget.max_wall_time_s:
                raise IncompleteTiming('max_wall_time_s')

        def query(scene, t, phase, releasing=(), grasping=()):
            guard()
            scene.apply(states)  # Both arms, then tools and pieces, before any query.
            result = scene.check(states, releasing=set(releasing), grasping=set(grasping))
            dwell_audits = []
            if request.get('timed_motion',{}).get('timing_provenance',{}).get('kind') == 'simulation_profile':
                for pid, path in profiles.items():
                    for event in path['events']:
                        if not event['time_s'] <= t <= event['time_s']+event['duration_s']:
                            continue
                        if phase == 'pre_events' and t == event['time_s']:
                            continue  # State transition precedes the stationary command-completion wait.
                        node = result.get('evidence',{}).get('tasks',{}).get(pid,{})
                        signature = {'joints': node.get('actual_joints',node.get('joints')),
                            'part':node.get('part_world'), 'fingers':node.get('measured_finger_positions_m'),
                            'tool':node.get('tool_state',node.get('closed')), 'native_part':node.get('part_pose_readback')}
                        key = (pid,event['time_s'])
                        reference = dwell_references.setdefault(key,copy.deepcopy(signature))
                        stationary = signature['joints'] is not None and signature['part'] is not None and signature == reference
                        dwell_audits.append({'task_id':pid,'event':event['event'],'start_s':event['time_s'],
                            'end_s':event['time_s']+event['duration_s'],'stationary':stationary})
                        if not stationary:
                            if result.get('status') != 'collision': result['status']='geometry_unresolved'
                            result.setdefault('evidence',{}).setdefault('unresolved',[]).append({'reason':'tool_dwell_state_not_stationary','task_id':pid})
            if result.get('status') not in ('pass', 'collision', 'geometry_unresolved'):
                raise ValueError('invalid_scene_check_status')
            if result['status'] == 'collision':
                witnesses = result.get('evidence', {}).get('witnesses', [])
                if not witnesses or any(not (
                    _number(w.get('distance_m')) and w['distance_m'] < 0 or
                    _number(w.get('intersection_volume_mm3')) and w['intersection_volume_mm3'] > 0)
                    for w in witnesses):
                    raise ValueError('measured_collision_witness_required')
            evidence['computation']['samples'] += 1
            evidence['samples'].append({'time_s': t, 'phase': phase,
                'waiting_robots': [*request.get('idle_robots', []), *[s['robot'] for s in states.values() if s['waiting']]],
                'tool_dwells':dwell_audits, 'result': copy.deepcopy(result)})
            if evidence['computation']['samples'] % self.budget.progress_every_samples == 0:
                emit('TIMED_BATCH PROGRESS ' + json.dumps({'time_s': t, **evidence['computation']}))
            if time.perf_counter() - started >= self.budget.max_wall_time_s and result['status'] == 'pass':
                raise IncompleteTiming('max_wall_time_s')
            return result

        try:
            request, profiles, times, timing_defined = parse_timed_batch(request)
            if 'timing_profile' in request['timed_motion']:
                from thesis.benchmarks.case2_timing_profile import validate_timing_profile
                evidence['timing_profile'] = validate_timing_profile(request['timed_motion']['timing_profile'])
                evidence['timing_authority'] = 'versioned shared simulation timing profile; not hardware measurements'
            evidence['hardware_timing_validated'] = False
            evidence['timing_provenance'] = request['timed_motion']['timing_provenance']
            evidence['missing_timing_parameters'] = request['timed_motion'].get('missing_parameters', [])
            evidence['synchronized_times_s'] = times
            emit('TIMED_BATCH START ' + json.dumps(asdict(self.budget), sort_keys=True))
            guard()
            with self.scene_factory(request) as scene:
                for task in request['tasks']:
                    pid, robot = task['task_id'], task['robot']
                    profile = profiles[pid]
                    if profile['waypoints'][0]['joints'] != scene.home(robot) or profile['waypoints'][-1]['joints'] != scene.home(robot):
                        raise IncompleteTiming('trajectory_must_start_and_end_HOME:' + pid)
                    states[pid] = {'task_id': pid, 'part': task['part'], 'robot': robot,
                        'joints': scene.home(robot), 'phase': 'source', 'closed': False,
                        'attachment': None, 'completed': False, 'waiting': False}
                for t in times:
                    guard()
                    evidence['computation']['temporal_instants'] += 1
                    events = {}
                    for pid, state in states.items():
                        profile = profiles[pid]
                        state['joints'] = joints_at(profile, t)
                        state['completed'] = t >= profile['waypoints'][-1]['time_s']
                        state['waiting'] = state['completed'] and t < times[-1]
                        if state['completed'] and (state['joints'] != scene.home(state['robot']) or state['phase'] != 'released' or state['closed']):
                            # A release at the last knot is checked after that event below.
                            if not any(e['event'] == 'release' and e['time_s'] == t for e in profile['events']):
                                raise IncompleteTiming('completed_task_must_be_HOME_open_empty:' + pid)
                        for event in profile['events']:
                            if event['time_s'] == t:
                                events[pid] = event['event']
                    releasing = [pid for pid, event in events.items() if event == 'release']
                    grasping = [pid for pid, event in events.items() if event == 'grasp']
                    result = query(scene, t, 'pre_events' if events else 'motion_or_wait', releasing, grasping)
                    if result['status'] != 'pass':
                        status, reason = result['status'], 'synchronized_sample_failed'
                        break
                    if events:
                        # All event gates passed on the common pre-state; apply atomically.
                        for pid, event in events.items():
                            state = states[pid]
                            if event == 'grasp':
                                state.update(attachment=scene.grasp_attachment(pid), phase='carried', closed=True)
                            else:
                                if state['phase'] != 'carried':
                                    raise ValueError('release_without_transport')
                                state.update(phase='released', closed=False, attachment=None)
                        result = query(scene, t, 'post_events')
                        if result['status'] != 'pass':
                            status, reason = result['status'], 'event_post_state_failed'
                            break
                else:
                    if not all(s['completed'] and s['phase'] == 'released' and not s['closed'] for s in states.values()):
                        raise IncompleteTiming('both_tasks_must_complete')
                    status = 'pass' if timing_defined else 'incomplete'
                    reason = (('sampled_simulation_timing_profile_passed' if request['timed_motion']['timing_provenance']['kind']=='simulation_profile' else 'sampled_timed_batch_passed') if timing_defined else
                              'missing_tool_actuation_durations' if evidence['missing_timing_parameters'] else 'synthetic_timing_not_physically_defined')
        except IncompleteTiming as exc:
            status, reason = 'incomplete', str(exc)
        except Exception as exc:
            status, reason = 'geometry_unresolved', 'scene_or_geometric_check_failed'
            evidence['error'] = {'type': type(exc).__name__, 'message': str(exc)}
        evidence['computation']['wall_time_s'] = time.perf_counter() - started
        evidence['task_states'] = {pid: {'completed': s['completed'], 'phase': s['phase'], 'waiting': s['waiting']} for pid, s in states.items()}
        if status == 'pass' and evidence['computation']['wall_time_s'] >= self.budget.max_wall_time_s:
            status, reason = 'incomplete', 'max_wall_time_s'
        complete = status == 'pass' and timing_defined
        if complete:
            after = copy.deepcopy(original_inventory)
            for task in request['tasks']:
                after[task['part']] = 'installed_goal'
            evidence['inventory_after'] = after
            evidence['inventory_update_count'] = 1
            evidence['inventory_transitions'] = [{'before': copy.deepcopy(original_inventory), 'after': copy.deepcopy(after)}]
        evidence.update(reason=reason, validation_complete=complete, batch_status=status)
        wire_status = 'not_run' if status == 'incomplete' else status
        check = {'status': wire_status, 'evidence': evidence}
        emit('TIMED_BATCH DONE ' + status + ' ' + json.dumps(evidence['computation']))
        return {'tasks': {task['task_id']: copy.deepcopy(check) for task in request.get('tasks', [])},
            'waits': copy.deepcopy(check), 'temporal': copy.deepcopy(check),
            'batch_status': status, 'validation_complete': complete, 'motion_feasible': False,
            'inventory_after': copy.deepcopy(evidence['inventory_after'])}
