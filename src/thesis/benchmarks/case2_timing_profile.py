"""Independent, versioned Case 2 simulation timing assumptions. No robot/CAD edits."""
import copy
import hashlib
import json
import math
from pathlib import Path

DEFAULT_PROFILE = Path(__file__).resolve().parents[1] / 'configs/case2_timing_profile_v1.json'


def load_timing_profile(path=DEFAULT_PROFILE):
    try:
        return json.loads(Path(path).read_text(encoding='utf-8'))
    except (OSError, ValueError) as exc:
        return {'profile_load_error': {'type': type(exc).__name__, 'message': str(exc)}}


def validate_timing_profile(value):
    errors = []
    def fail(path, code):
        errors.append({'path': path, 'code': code})
    def keys(obj, required, path):
        if not isinstance(obj, dict) or set(obj) != set(required):
            errors.append({'path':path,'code':'timing_profile_keys_mismatch',
                           'missing':sorted(set(required)-set(obj)) if isinstance(obj,dict) else list(required),
                           'extra':sorted(set(obj)-set(required)) if isinstance(obj,dict) else []})
            return False
        return True
    def positive(number, path):
        try:
            valid = type(number) in (int,float) and math.isfinite(number) and number > 0
        except OverflowError:
            valid = False
        if not valid:
            fail(path, 'timing_parameter_positive_finite_required')
    required = ('schema','version','scope','timing_basis','tool_effect','joint_motion',
                'tool_durations_s','max_dwell_sample_dt_s','provenance')
    if keys(value, required, '$'):
        for name, expected in [('schema','case2_timing_profile_v1'),('scope','all_case2_experimental_methods'),
                               ('timing_basis','simulation_assumptions'),('tool_effect','step_at_event_start_then_stationary_dwell')]:
            if value[name] != expected:
                fail(name, 'unsupported_timing_profile_contract')
        if type(value['version']) is not int or value['version'] != 1:
            fail('version', 'unsupported_timing_profile_version')
        if keys(value['joint_motion'], ('UR5e','Fanuc'), 'joint_motion'):
            for robot, row in value['joint_motion'].items():
                if keys(row, ('velocity_rad_s','acceleration_rad_s2'), 'joint_motion.'+robot):
                    for name, number in row.items(): positive(number, 'joint_motion.'+robot+'.'+name)
        if keys(value['tool_durations_s'], ('HandE_close','HandE_open','vacuum_on','vacuum_off'), 'tool_durations_s'):
            for name, number in value['tool_durations_s'].items(): positive(number, 'tool_durations_s.'+name)
        positive(value['max_dwell_sample_dt_s'], 'max_dwell_sample_dt_s')
        provenance = ('UR5e_motion','Fanuc_motion','HandE_durations','vacuum_durations','dwell_sampling','tool_effect')
        if keys(value['provenance'], provenance, 'provenance'):
            for name, text in value['provenance'].items():
                if not isinstance(text,str) or not text.strip(): fail('provenance.'+name, 'timing_provenance_required')
    normalized = None
    if not errors:
        try:
            normalized = json.loads(json.dumps(value,allow_nan=False))
        except (TypeError,ValueError): fail('$','finite_serializable_timing_profile_required')
    sha = (hashlib.sha256(json.dumps(normalized,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
           if normalized is not None else None)
    return {'validation_complete': not errors, 'status': 'valid' if not errors else 'incomplete',
            'failure_reasons': sorted({e['code'] for e in errors}), 'failure_details': errors,
            'profile': normalized, 'sha256': sha, 'hardware_timing_validated': False}


def tool_duration(profile, robot, event):
    name = ('HandE_close' if event=='grasp' else 'HandE_open') if robot=='UR5e' else ('vacuum_on' if event=='grasp' else 'vacuum_off')
    return profile['tool_durations_s'][name]


def apply_profile_dwells(trace, profile, max_samples=256):
    """Shift only timestamps; add constant-position holds after existing events."""
    check = validate_timing_profile(profile)
    if not check['validation_complete']:
        from thesis.benchmarks.case2_timed_batch_motion import IncompleteTiming
        raise IncompleteTiming('invalid_case2_timing_profile_v1')
    trace = copy.deepcopy(trace)
    motion = trace['request']['timed_motion']
    path = motion['trajectories']['P3']
    old_events = copy.deepcopy(path['events'])
    for event in old_events:
        event['duration_s'] = tool_duration(profile,'UR5e',event['event'])
    def shifted(t):
        return t + sum(e['duration_s'] for e in old_events if e['time_s'] < t)
    for knot in path['waypoints']: knot['time_s'] = shifted(knot['time_s'])
    for row in trace['waypoint_expectations']: row['time_s'] = shifted(row['time_s'])
    for row in trace['segments']:
        start = row['start_time_s']
        row['start_time_s'] = shifted(start) + sum(e['duration_s'] for e in old_events if e['time_s']==start)
        row['end_time_s'] = shifted(row['end_time_s'])
    new_events = []
    for event in old_events:
        start, duration = shifted(event['time_s']), event['duration_s']
        ratio = duration / profile['max_dwell_sample_dt_s']
        n = math.ceil(ratio) if math.isfinite(ratio) else max_samples+1
        if n > max_samples:
            from thesis.benchmarks.case2_timed_batch_motion import IncompleteTiming
            raise IncompleteTiming('max_generated_dwell_samples')
        q = next(k['joints'] for k in path['waypoints'] if k['time_s']==start)
        dwell_times = [start + duration*i/n for i in range(1,n+1)]
        path['waypoints'].extend({'time_s': t, 'joints': list(q)} for t in dwell_times)
        new_events.append({'event':event['event'],'time_s':start,'duration_s':duration,'effect_at':'start','tool_action':'HandE_close' if event['event']=='grasp' else 'HandE_open'})
    path['waypoints'].sort(key=lambda k:k['time_s'])
    path['events'] = new_events
    motion['sample_times_s'] = [k['time_s'] for k in path['waypoints']]
    motion['missing_parameters'] = []
    motion['timing_profile'] = check['profile']
    motion['timing_profile_sha256'] = check['sha256']
    motion['timing_provenance'] = {'kind':'simulation_profile','reference':'case2_timing_profile_v1:'+check['sha256']}
    trace['timing_profile'] = check
    trace['simulated_task_duration_s'] = path['waypoints'][-1]['time_s']
    trace['tool_wait_duration_s'] = sum(e['duration_s'] for e in new_events)
    trace['event_timeline'] = [{**e,'ready_time_s':e['time_s']+e['duration_s']} for e in new_events]
    return trace
