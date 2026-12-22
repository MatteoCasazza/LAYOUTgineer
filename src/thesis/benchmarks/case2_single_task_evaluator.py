"""Bounded sequential Case 2 integration. No parallel-task decomposition."""
import copy
from dataclasses import asdict, dataclass
import math
import time
from types import SimpleNamespace

from thesis.benchmarks.case2_candidate import TASKS
from thesis.benchmarks.case2_domain import validate_case2_candidate
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_timing_profile import load_timing_profile, validate_timing_profile, tool_duration


@dataclass(frozen=True)
class CandidateBudget:
    max_wall_time_s: float = 240.
    max_ik_trials: int = 1092
    max_segments: int = 3584
    max_samples: int = 14000
    max_cad_verifications: int = 224

    def __post_init__(self):
        for name, value in asdict(self).items():
            if name == 'max_wall_time_s':
                if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                    raise ValueError(name + ' must be positive and finite')
            elif type(value) is not int or value <= 0:
                raise ValueError(name + ' must be a positive integer')


def build_single_task_timed_trace(request, evidence, profile, max_samples):
    """Clock only the selected seven verified edges, using the existing metric."""
    from thesis.evaluator.waypoint_motion_validator import WaypointMotionValidator as Model
    from thesis.benchmarks.case2_timed_batch_motion import IncompleteTiming
    check = validate_timing_profile(profile)
    if not check['validation_complete']:
        raise IncompleteTiming('invalid_timing_profile')
    pid, robot = request['tasks'][0]['task_id'], request['tasks'][0]['robot']
    path = evidence['sampled_joint_path']
    edges = [path['explored_edges'][i] for i in path['selected_edge_indices']]
    chain = ('HOME_start', 'pre_grasp', 'grasp', 'retreat_pick', 'pre_place', 'place', 'retreat_place', 'HOME_end')
    if len(edges) != 7 or any((e['from'], e['to']) != (a, b) for e, a, b in zip(edges, chain, chain[1:])):
        raise IncompleteTiming('complete_seven_edge_HOME_chain_required')
    params = profile['joint_motion'][robot]
    velocity, acceleration = params['velocity_rad_s'], params['acceleration_rad_s2']
    model = SimpleNamespace(cycle_time_joint_velocity=velocity, cycle_time_joint_acceleration=acceleration)
    model.estimate_single_joint_motion_time = lambda d: Model.estimate_single_joint_motion_time(model, d)
    knots, segments, events = [], [], []
    clock = arm_time = 0.

    def add(t, q):
        if knots and t == knots[-1]['time_s']:
            if q != knots[-1]['joints']:
                raise IncompleteTiming('joint_discontinuity')
            return
        if len(knots) >= max_samples:
            raise IncompleteTiming('max_generated_timed_samples')
        knots.append({'time_s': t, 'joints': list(q)})

    # Clock each verified straight leg; a detour must never be timed as its chord.
    motion_edges = []
    for edge in edges:
        legs = edge.get('motion_segments', [edge])
        if (not edge['segment_ok'] or not legs
            or legs[0]['from_candidate']['joint_solution'] != edge['from_candidate']['joint_solution']
            or legs[-1]['to_candidate']['joint_solution'] != edge['to_candidate']['joint_solution']
            or any('boundary_event' in leg for leg in legs[:-1])
            or legs[-1].get('boundary_event') != edge.get('boundary_event')):
            raise IncompleteTiming('detour_legs_or_boundary_unverified')
        motion_edges.extend(legs)
    previous = None
    for edge in motion_edges:
        samples = edge['samples']
        q0, q1 = edge['from_candidate']['joint_solution'], edge['to_candidate']['joint_solution']
        if (not edge['segment_ok'] or len(samples) != edge['interval_count'] + 1
            or any(not s['collision_free'] for s in samples)
            or samples[0]['alpha'] != 0 or samples[-1]['alpha'] != 1
            or samples[0]['joints_rad'] != q0 or samples[-1]['joints_rad'] != q1
            or previous is not None and previous != q0):
            raise IncompleteTiming('selected_edge_unverified_or_discontinuous')
        previous = q1
        metric = Model.estimate_segment_motion_time(model, q0, q1)
        duration = metric['estimated_motion_time_s']
        distance = max(abs(a-b) for a, b in zip(q0, q1))
        ramp = min(velocity / acceleration, math.sqrt(distance / acceleration))
        ramp_distance = .5 * acceleration * ramp * ramp
        for s in samples:
            alpha, travelled = s['alpha'], s['alpha'] * distance
            if alpha == 0: local = 0.
            elif alpha == 1: local = duration
            elif travelled <= ramp_distance: local = math.sqrt(2 * travelled / acceleration)
            elif travelled >= distance - ramp_distance: local = duration - math.sqrt(2 * (distance-travelled) / acceleration)
            else: local = ramp + (travelled-ramp_distance) / velocity
            add(clock + local, s['joints_rad'])
        segments.append({'from': edge['from'], 'to': edge['to'], 'start_time_s': clock,
                         'end_time_s': clock+duration, **metric})
        arm_time += duration
        clock += duration
        if edge['to'] in ('grasp', 'place'):
            boundary = edge.get('boundary_event', {})
            if edge['to'] == 'place' and not (boundary.get('executed') and boundary.get('post_release_pass')):
                raise IncompleteTiming('exact_goal_release_not_verified')
            if edge['to'] == 'grasp' and not boundary.get('snapshot', {}).get('collision_free'):
                raise IncompleteTiming('grasp_boundary_not_verified')
            event = 'grasp' if edge['to'] == 'grasp' else 'release'
            dwell = tool_duration(profile, robot, event)
            events.append({'event': event, 'time_s': clock, 'duration_s': dwell, 'effect_at': 'start'})
            count = math.ceil(dwell / profile['max_dwell_sample_dt_s'])
            if count > max_samples:
                raise IncompleteTiming('max_generated_dwell_samples')
            for i in range(1, count+1):
                add(clock + dwell*i/count, q1)
            clock += dwell
    timed = copy.deepcopy(request)
    timed['timed_motion'] = {'time_unit': 's', 'timing_profile': check['profile'],
        'timing_profile_sha256': check['sha256'],
        'timing_provenance': {'kind': 'simulation_profile', 'reference': 'case2_timing_profile_v1:'+check['sha256']},
        'missing_parameters': [], 'waiting_robots': {r: {'state': 'HOME_open_empty'} for r in request['idle_robots']},
        'sample_times_s': [k['time_s'] for k in knots],
        'trajectories': {pid: {'interpolation': 'explicit_samples', 'waypoints': knots, 'events': events}}}
    return {'request': timed, 'selected_edges': edges, 'motion_edges': motion_edges, 'segments': segments,
            'arm_motion_duration_s': arm_time, 'tool_wait_duration_s': sum(e['duration_s'] for e in events),
            'simulated_task_duration_s': clock}


def _temporal_replay(trace, request, budget, progress):
    from thesis.benchmarks.case2_timed_batch_motion import TimedBatchMotionChecker
    from thesis.benchmarks.case2_timed_batch_pybullet import open_case2_timed_direct_scene
    factory = None
    if request['tasks'][0]['part'] == 'P3':
        from thesis.benchmarks.case2_p3_timed_trace import RecordedP3CAD
        from thesis.benchmarks.case2_pybullet_batch_validator import _private, ROOT
        recorded = {'response': {'tasks': {'P3': {'evidence': {'whole_task_selected_segments': trace['selected_edges']}}}}}
        cached = RecordedP3CAD(recorded)
        module = _private('_serial_P3_CAD', ROOT/'scripts/case2/diagnostics/case2_p3_p0_cad_fallback.py')
        fallback = module.P3AssemblyFallback(cached)
        factory = lambda req: open_case2_timed_direct_scene(req, part_fallback=fallback, goal_cad=cached)
    return TimedBatchMotionChecker(factory, budget=budget, progress=progress).validate_batch(trace['request'])


def evaluate_single_task_candidate(candidate, *, definition=None, motion_validator=None,
        temporal_validator=None, task_budget=None, candidate_budget=None, timing_profile=None, progress=print):
    """Search then timed replay; commit only after HOME and tool holds both pass."""
    from thesis.benchmarks.case2_evaluator import build_case2_batch_requests, _checked_response
    from thesis.benchmarks.case2_pybullet_batch_validator import PyBulletSingleTaskBatchValidator
    from thesis.benchmarks.case2_timed_batch_motion import TemporalCheckBudget
    started = time.perf_counter()
    task_budget = (task_budget if task_budget is not None else motion_validator.budget
                   if isinstance(motion_validator, PyBulletSingleTaskBatchValidator)
                   else MotionBudget(max_segments=512, max_samples=2000))
    candidate_budget = candidate_budget if candidate_budget is not None else CandidateBudget()
    if not isinstance(task_budget, MotionBudget) or not isinstance(candidate_budget, CandidateBudget):
        raise TypeError('Explicit MotionBudget and CandidateBudget instances required')
    emit = (lambda msg: print(msg, flush=True)) if progress is print else progress
    cost = dict(batch_validator_calls=0, temporal_validator_calls=0, ik_trials=0, branches=0,
                segments=0, samples=0, cad_verifications=0)
    result = {'schema': 'case2_single_task_evaluation_v1', 'implementation_scope': 'single_task_search_and_timed_replay',
        'candidate': None, 'candidate_sha256': None, 'in_domain': None, 'domain_result': None,
        'evaluation_status': 'incomplete', 'validation_complete': False, 'simulation_complete': False,
        'motion_feasible': False, 'hardware_timing_validated': False, 'physical_validation_status': 'sampled_simulation_only',
        'motion_validation_status': 'not_run', 'failure_reasons': [], 'failure_details': [],
        'task_results': [], 'batch_results': [], 'inventory': {p:'installed_goal' if p=='P0' else 'source' for p in ('P0', *TASKS)},
        'inventory_transitions': [], 'computation': cost,
        'budget': {'candidate': asdict(candidate_budget), 'per_task': asdict(task_budget), 'scope': 'search plus timed replay, including holds and cleanup'},
        'versions': {'scene': 'v2', 'frames': 'v2', 'release': 'deterministic_exact_goal_pose'},
        'cycle_time_s': None, 'makespan_s': None, 'task_durations_s': None, 'physical_cycle_time_s': None,
        'J': None, 'objective': None, 'ranking_key': None}

    def finish(status, reason=None, **details):
        result['evaluation_status'] = status
        result['motion_validation_status'] = status
        cost['wall_time_s'] = time.perf_counter()-started
        if reason:
            result['failure_reasons'].append(reason)
            result['failure_details'].append({'code': reason, **details})
        for row in result['task_results']:
            if row['status'] == 'not_run': row['blocked_by'] = reason or status
        if emit: emit('CASE2 DONE '+status+' '+str(cost))
        return result

    def remaining():
        return candidate_budget.max_wall_time_s-(time.perf_counter()-started)

    def charge(stats):
        for key in ('ik_trials','branches','segments','samples','cad_verifications'):
            value = stats.get(key, 0)
            if type(value) is not int or value < 0:
                raise ValueError('invalid computational counter: '+key)
            cost[key] += value

    if emit: emit('CASE2 START '+str(result['budget']))
    domain = validate_case2_candidate(candidate, definition)
    result.update(candidate=domain['candidate'], candidate_sha256=domain['candidate_sha256'],
                  in_domain=domain['in_domain'], domain_result=domain)
    canonical = domain['candidate']
    if canonical is not None:
        result['task_results'] = [{'task_id': pid, 'batch_index': i, **copy.deepcopy(canonical['allocation'][pid]),
                                  'status':'not_run', 'blocked_by':None}
                                 for i,batch in enumerate(canonical['schedule']['batches']) for pid in batch]
    if domain['in_domain'] is False:
        return finish('domain_rejected', 'candidate_domain_rejected', evidence=domain)
    if not domain['validation_complete'] or domain['in_domain'] is not True:
        return finish('incomplete', 'domain_validation_incomplete', evidence=domain)
    from thesis.benchmarks.case2_reachability_preflight_v1 import rejection
    blocked = rejection(canonical, domain, result)
    if blocked is not None:
        result.update(blocked)
        return result
    profile = validate_timing_profile(load_timing_profile() if timing_profile is None else timing_profile)
    result['timing_profile'] = profile
    if not profile['validation_complete']:
        return finish('incomplete', 'invalid_timing_profile_v1', evidence=profile)
    requests = build_case2_batch_requests(canonical)
    lookup = {(row['batch_index'],row['task_id']):row for row in result['task_results']}
    result['backend_authority'] = ('injected_validation' if (motion_validator is not None and not isinstance(motion_validator, PyBulletSingleTaskBatchValidator)) or temporal_validator is not None
                                   else 'PyBullet_DIRECT_sampled_simulation')
    durations = {}
    mapping = {'pass':'pass', 'collision':'collision', 'path_search_exhausted':'path_search_exhausted',
               'geometry_unresolved':'unresolved', 'not_run':'incomplete'}
    for request in requests:
        ids = [t['task_id'] for t in request['tasks']]
        if len(ids) != 1:
            for pid in ids: lookup[request['batch_index'],pid]['status'] = 'incomplete'
            result['batch_results'].append({'batch_index':request['batch_index'], 'status':'incomplete',
                                            'reason':'parallel_batch_not_supported', 'task_ids':ids})
            return finish('incomplete', 'parallel_batch_not_supported', batch_index=request['batch_index'], task_ids=ids)
        bounded = asdict(task_budget)
        bounded['max_wall_time_s'] = min(task_budget.max_wall_time_s, remaining())
        for key in ('ik_trials','segments','samples','cad_verifications'):
            name = 'max_'+key
            bounded[name] = min(bounded[name], getattr(candidate_budget,name)-cost[key])
        if any(bounded[k] <= 0 for k in ('max_wall_time_s','max_ik_trials','max_segments','max_samples','max_cad_verifications')):
            return finish('incomplete', 'candidate_budget_exhausted_before_task', task_id=ids[0])
        pid = ids[0];row = lookup[request['batch_index'],pid];task_started = time.perf_counter()
        request['inventory_before_batch'] = copy.deepcopy(result['inventory'])
        request['installed_before_batch'] = [p for p,s in result['inventory'].items() if s=='installed_goal']
        request['domain_input_sha256'] = copy.deepcopy(domain['input_sha256'])
        request['timing_profile'] = copy.deepcopy(profile['profile'])
        request['timing_profile_sha256'] = profile['sha256']
        request['execution_budget'] = copy.deepcopy(bounded)
        entry = {'batch_index':request['batch_index'], 'request':copy.deepcopy(request), 'budget':bounded}
        result['batch_results'].append(entry)
        if emit: emit('CASE2 TASK START '+pid+' budget='+str(bounded))
        try:
            if isinstance(motion_validator, PyBulletSingleTaskBatchValidator):
                # Keep caller configuration immutable; enforce the actual residual caps.
                validator = copy.copy(motion_validator)
                validator.budget = MotionBudget(**bounded)
                validator.progress = emit
                validator.requests = []
            else:
                validator = motion_validator if motion_validator is not None else PyBulletSingleTaskBatchValidator(budget=MotionBudget(**bounded),progress=emit)
            cost['batch_validator_calls'] += 1
            response = _checked_response(validator.validate_batch(copy.deepcopy(request)),ids)
            entry['motion_response'] = response
            evidence = response['tasks'][pid].get('evidence',{})
            motion_cost = evidence.get('computation',{})
            charge(motion_cost)
            entry['computation'] = {'search':copy.deepcopy(motion_cost)}
            failed = [c for c in (response['tasks'][pid],response['waits'],response['temporal']) if c['status']!='pass']
            if failed:
                check = min(failed,key=lambda c: ('collision','path_search_exhausted','geometry_unresolved','not_run').index(c['status']))
                status = mapping[check['status']]
                row.update(status=status, validation=copy.deepcopy(check))
                entry['status'] = status
                return finish(status, evidence.get('reason',check['status']), task_id=pid)
            if any(motion_cost.get(k,0)>bounded['max_'+k] or cost[k]>getattr(candidate_budget,'max_'+k)
                   for k in ('ik_trials','segments','samples','cad_verifications')):
                row['status']='incomplete'
                return finish('incomplete','reported_search_cost_exceeds_budget',task_id=pid)
            wall_left = min(remaining(),bounded['max_wall_time_s']-(time.perf_counter()-task_started))
            samples_left = min(bounded['max_samples']-motion_cost.get('samples',0),candidate_budget.max_samples-cost['samples'])
            if wall_left <= 0 or samples_left <= 0:
                row['status'] = 'incomplete'
                return finish('incomplete','budget_exhausted_before_timed_replay',task_id=pid)
            trace = build_single_task_timed_trace(request,evidence,profile['profile'],samples_left)
            # Trace construction is part of the same task/candidate wall budget.
            wall_left = min(remaining(),bounded['max_wall_time_s']-(time.perf_counter()-task_started))
            if wall_left <= 0:
                row['status']='incomplete'
                return finish('incomplete','budget_exhausted_before_timed_replay',task_id=pid)
            temporal_budget = TemporalCheckBudget(max_samples=samples_left,max_wall_time_s=wall_left,
                                                 progress_every_samples=task_budget.progress_every_samples)
            cost['temporal_validator_calls'] += 1
            timed = (temporal_validator.validate_batch(copy.deepcopy(trace['request'])) if temporal_validator is not None
                     else _temporal_replay(trace,request,temporal_budget,emit))
            timed = _checked_response(timed,ids)
            entry['temporal_response'] = timed
            temporal_cost = timed['temporal'].get('evidence',{}).get('computation',{})
            charge(temporal_cost)
            entry['computation']['timed_replay'] = copy.deepcopy(temporal_cost)
            checks = [timed['tasks'][pid],timed['waits'],timed['temporal']]
            if any(c['status']!='pass' for c in checks) or timed.get('batch_status','pass')!='pass':
                failed_checks = [c for c in checks if c['status']!='pass']
                failing = (min(failed_checks,key=lambda c: ('collision','path_search_exhausted','geometry_unresolved','not_run').index(c['status']))
                           if failed_checks else {'status':'not_run'})
                status = mapping[failing['status']]
                row.update(status=status, validation=copy.deepcopy(failing));entry['status']=status
                return finish(status,'timed_task_not_completed',task_id=pid)
            completion = timed.get('temporal',{}).get('evidence',{}).get('task_states',{}).get(pid,{})
            if timed.get('validation_complete') is not True or completion.get('completed') is not True or completion.get('phase')!='released':
                row['status']='incomplete'
                return finish('incomplete','timed_HOME_completion_not_established',task_id=pid)
            if (remaining() <= 0 or time.perf_counter()-task_started >= bounded['max_wall_time_s']
                or any(cost[k]>getattr(candidate_budget,'max_'+k)
                       or motion_cost.get(k,0)+temporal_cost.get(k,0)>bounded['max_'+k]
                       for k in ('ik_trials','segments','samples','cad_verifications'))):
                row['status']='incomplete'
                return finish('incomplete','budget_exhausted_after_timed_replay',task_id=pid)
            durations[pid] = trace['simulated_task_duration_s']
            row.update(status='pass',duration_s=durations[pid],arm_motion_duration_s=trace['arm_motion_duration_s'],
                       tool_wait_duration_s=trace['tool_wait_duration_s'])
            entry.update(status='pass',timing={k:trace[k] for k in ('segments','arm_motion_duration_s','tool_wait_duration_s','simulated_task_duration_s')})
            before = copy.deepcopy(result['inventory'])
            result['inventory'][pid] = 'installed_goal'
            result['inventory_transitions'].append({'task_id':pid,'before':before,'after':copy.deepcopy(result['inventory'])})
            if emit: emit('CASE2 TASK PASS '+pid+' duration_s='+str(durations[pid]))
        except Exception as exc:
            row['status']='incomplete';entry['status']='incomplete'
            return finish('incomplete','task_integration_error',task_id=pid,error_type=type(exc).__name__,message=str(exc))
        finally:
            row['wall_time_s'] = time.perf_counter()-task_started
            entry['wall_time_s'] = row['wall_time_s']
    if len(durations) != 7 or set(durations)!=set(TASKS):
        return finish('incomplete','seven_complete_tasks_required')
    result.update(validation_complete=True,simulation_complete=True,cycle_time_s=sum(durations.values()),
                  task_durations_s=durations, makespan_s=sum(durations.values()))
    return finish('pass')
