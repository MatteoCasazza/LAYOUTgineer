"""Opt-in serial cycle evaluator with explicit persistent state and final HOME.

The candidate remains the existing validated layout/allocation/order container;
execution semantics are explicitly overridden and fingerprinted as case2_cycle_v2.
No parallel batch is silently serialized. The backend owns one persistent scene.
"""
import copy
from dataclasses import asdict
import hashlib
import json
import math
import time
from types import SimpleNamespace

from thesis.benchmarks.case2_candidate import ROBOTS, TASKS
from thesis.benchmarks.case2_domain import validate_case2_candidate
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_timing_profile import load_timing_profile, validate_timing_profile, tool_duration

VARIANT = 'case2_cycle_v2'
STAGES = ('pre_grasp', 'grasp', 'retreat_pick', 'pre_place', 'place', 'retreat_place')


class CycleStop(RuntimeError):
    def __init__(self, reason, status='path_search_exhausted'):
        self.status = status
        super().__init__(reason)


class CycleBudget:
    """One candidate ledger; task and final-return scopes never reset total costs."""
    def __init__(self, task=None, candidate=None, clock=time.perf_counter):
        self.task = task or MotionBudget(max_segments=512, max_samples=2000)
        self.candidate = candidate or CandidateBudget()
        if not isinstance(self.task, MotionBudget) or not isinstance(self.candidate, CandidateBudget):
            raise TypeError('MotionBudget and CandidateBudget required')
        self.clock, self.started = clock, clock()
        self.total = dict(samples=0, segments=0, ik_trials=0, cad_verifications=0)
        self.begin('initial_HOME')

    def begin(self, name):
        self.name, self.scope_started = name, self.clock()
        self.local = dict.fromkeys(self.total, 0)

    def guard(self):
        now = self.clock()
        if now-self.started >= self.candidate.max_wall_time_s:
            raise CycleStop('candidate_max_wall_time_s')
        if now-self.scope_started >= self.task.max_wall_time_s:
            raise CycleStop('task_max_wall_time_s')

    def charge(self, name):
        self.guard()
        if self.total[name] >= getattr(self.candidate, 'max_'+name):
            raise CycleStop('candidate_max_'+name)
        if self.local[name] >= getattr(self.task, 'max_'+name):
            raise CycleStop('task_max_'+name)
        self.total[name] += 1; self.local[name] += 1

    def residual(self):
        self.guard()
        return {'max_wall_time_s': min(self.candidate.max_wall_time_s-(self.clock()-self.started),
                    self.task.max_wall_time_s-(self.clock()-self.scope_started)),
            **{'max_'+k: min(getattr(self.candidate, 'max_'+k)-self.total[k],
                             getattr(self.task, 'max_'+k)-self.local[k]) for k in self.total}}

    def report(self):
        return {**self.total, 'wall_time_s': self.clock()-self.started}


def motion_clock(q0, q1, robot, profile):
    from thesis.evaluator.waypoint_motion_validator import WaypointMotionValidator as Model
    params = profile['joint_motion'][robot]
    v, a = params['velocity_rad_s'], params['acceleration_rad_s2']
    model = SimpleNamespace(cycle_time_joint_velocity=v, cycle_time_joint_acceleration=a)
    model.estimate_single_joint_motion_time = lambda d: Model.estimate_single_joint_motion_time(model, d)
    metric = Model.estimate_segment_motion_time(model, q0, q1)
    duration = metric['estimated_motion_time_s']
    distance = max(abs(b-a0) for a0, b in zip(q0, q1))
    ramp = min(v/a, math.sqrt(distance/a))
    ramp_distance = .5*a*ramp*ramp
    def at(alpha):
        travelled = alpha*distance
        if alpha == 0 or distance == 0: return 0.
        if alpha == 1: return duration
        if travelled <= ramp_distance: return math.sqrt(2*travelled/a)
        if travelled >= distance-ramp_distance: return duration-math.sqrt(2*(distance-travelled)/a)
        return ramp+(travelled-ramp_distance)/v
    return metric, at


class CycleEngine:
    """Search probes are separate from replay; only checked replay advances state."""
    def __init__(self, backend, state, ledger, profile, seed=7, progress=None):
        if type(seed) is not int or not 0 <= seed < 2**64:
            raise ValueError('seed must be an integer in [0, 2**64)')
        self.backend, self.state, self.ledger, self.profile = backend, copy.deepcopy(state), ledger, profile
        self.seed, self.progress = seed, progress
        self.connections, self.events, self.timeline, self.commits = [], [], [], []

    def emit(self, text):
        if self.progress: self.progress(VARIANT+' '+text)

    def sample(self, state, robot, task, phase, contact=False):
        self.ledger.charge('samples')
        report = self.backend.check(copy.deepcopy(state), robot, task, phase, contact)
        self.ledger.guard()
        if report['status'] != 'pass':
            self.failure = report
            raise CycleStop('sample_rejected', report['status'])
        observed = report['state']
        if observed['robots'] != state['robots'] or observed['inventory'] != state['inventory'] or observed['time_s'] != state['time_s']:
            raise CycleStop('backend_changed_persistent_robot_inventory_or_clock', 'incomplete')
        for pid, piece in state['parts'].items():
            actual = observed['parts'][pid]
            if (any(actual[k] != piece[k] for k in ('phase', 'holder', 'attachment'))
                or piece['phase'] != 'carried' and actual['world_transform'] != piece['world_transform']):
                raise CycleStop('backend_changed_fixed_piece:'+pid, 'incomplete')
        return report

    def connect(self, robot, task, stage, target, *, direct_only=False):
        before = copy.deepcopy(self.state)
        previous_stage = before['robots'][robot].get('stage', 'HOME_start')
        phase = ('initial_retreat' if previous_stage == 'place' else 'motion')
        entry = {'robot': robot, 'task': task, 'from': previous_stage, 'to': stage,
                 'from_joints_rad': before['robots'][robot]['joints_rad'], 'target_joints_rad': list(target)}
        self.connections.append(entry)
        self.emit('EDGE '+str(task)+' '+previous_stage+' -> '+stage)
        plan = self.backend.plan(before, robot, task, stage, list(target), self.ledger,
                                 seed=self.seed, direct_only=direct_only)
        entry['search'] = plan
        self.ledger.guard()
        if plan['status'] != 'pass':
            raise CycleStop(plan.get('reason', 'connection_search_exhausted'))
        legs = plan['legs']
        if not legs or legs[0]['samples'][0]['joints_rad'] != entry['from_joints_rad'] or legs[-1]['samples'][-1]['joints_rad'] != list(target):
            raise CycleStop('planner_endpoint_discontinuity', 'incomplete')
        # Explicit restoration of the last committed motion state after search probes.
        # No HOME reset: replay starts at the exact incoming joints of BOTH robots.
        self.backend.apply(copy.deepcopy(before))
        entry['replay'] = []
        for leg_index, leg in enumerate(legs):
            samples = leg['samples']
            q0 = self.state['robots'][robot]['joints_rad']
            if not leg['segment_ok'] or samples[0]['joints_rad'] != q0 or any(not s['collision_free'] for s in samples):
                raise CycleStop('unverified_or_discontinuous_leg', 'incomplete')
            metric, local_time = motion_clock(q0, samples[-1]['joints_rad'], robot, self.profile)
            t0 = self.state['time_s']
            leg_report = {'leg_index': leg_index, 'start_time_s': t0, **metric, 'samples': []}
            entry['replay'].append(leg_report)
            for i, sample in enumerate(samples):
                if len(samples) < 2 or sample['alpha'] != i/(len(samples)-1):
                    raise CycleStop('invalid_sample_parameterization', 'incomplete')
                trial = copy.deepcopy(self.state)
                trial['robots'][robot]['joints_rad'] = list(sample['joints_rad'])
                trial['time_s'] = t0+local_time(sample['alpha'])
                final = leg_index == len(legs)-1 and i == len(samples)-1
                query_phase = 'PLACE_gate' if final and stage == 'place' else phase
                row = self.sample(trial, robot, task, query_phase, final and stage == 'grasp')
                self.state = row['state']
                leg_report['samples'].append(row)
            leg_report['end_time_s'] = self.state['time_s']
        self.state['robots'][robot]['stage'] = stage
        entry['status'] = 'pass'
        return entry

    def event(self, task, robot, event):
        before = copy.deepcopy(self.state)
        if event not in ('grasp', 'release'):
            raise ValueError('Unknown tool event')
        trial = self.backend.tool_event(before, task, robot, event)
        other = next(r for r in ROBOTS if r != robot)
        arm, piece = trial['robots'][robot], trial['parts'][task]
        if (trial['inventory'] != before['inventory'] or trial['robots'][other] != before['robots'][other]
            or arm['joints_rad'] != before['robots'][robot]['joints_rad']
            or arm['tool_closed'] != (event == 'grasp') or arm['holding'] != (task if event == 'grasp' else None)
            or piece['phase'] != ('carried' if event == 'grasp' else 'released')
            or any(trial['parts'][pid] != row for pid, row in before['parts'].items() if pid != task)):
            raise CycleStop('tool_event_changed_unrelated_state_or_inventory', 'incomplete')
        duration = tool_duration(self.profile, robot, event)
        count = math.ceil(duration/self.profile['max_dwell_sample_dt_s'])
        row = {'task': task, 'robot': robot, 'event': event, 'time_s': before['time_s'],
               'duration_s': duration, 'before': before, 'samples': []}
        self.events.append(row)
        for i in range(count+1):
            trial['time_s'] = before['time_s']+duration*i/count
            checked = self.sample(trial, robot, task, event, event == 'grasp')
            self.state, trial = checked['state'], checked['state']
            row['samples'].append(checked)
        row.update(status='pass', after=copy.deepcopy(self.state))
        return row

    def commit_task(self, task, robot):
        arm, piece = self.state['robots'][robot], self.state['parts'][task]
        if (arm['stage'] != 'retreat_place' or arm['holding'] is not None or arm['tool_closed']
            or piece['phase'] != 'released' or piece['world_transform'] != self.backend.goals[task]):
            raise CycleStop('task_release_retreat_not_verified', 'incomplete')
        if not any(e['task'] == task and e['event'] == 'release' and e.get('status') == 'pass' for e in self.events):
            raise CycleStop('verified_release_event_missing', 'incomplete')
        if not any(e['task'] == task and e['to'] == 'retreat_place' and e.get('status') == 'pass' for e in self.connections):
            raise CycleStop('verified_retreat_edge_missing', 'incomplete')
        if self.state['inventory'][task] != 'source':
            raise CycleStop('duplicate_inventory_commit', 'incomplete')
        before = copy.deepcopy(self.state['inventory'])
        self.state['inventory'][task] = 'installed_goal'
        self.commits.append({'task': task, 'time_s': self.state['time_s'], 'before': before,
                             'after': copy.deepcopy(self.state['inventory']), 'state': copy.deepcopy(self.state)})
        self.emit('COMMIT '+task+' after release and retreat')

    def task(self, task, assignment):
        robot = assignment['robot']
        self.ledger.begin(task)
        for stage in STAGES:
            options = self.backend.candidates(self.state, robot, task, stage, self.ledger)
            passed = False
            for candidate in options:
                try:
                    self.connect(robot, task, stage, candidate['joints_rad'],
                        direct_only=stage == 'retreat_place' and self.state['parts'][task].get('release_contact_active', False))
                    passed = True
                    break
                except CycleStop as exc:
                    self.ledger.guard()
                    if exc.status != 'path_search_exhausted': raise
            if not passed:
                raise CycleStop('endpoint_connections_exhausted:'+task+':'+stage)
            if stage in ('grasp', 'place'):
                self.event(task, robot, 'grasp' if stage == 'grasp' else 'release')
        self.commit_task(task, robot)

    def finish(self):
        for robot in ROBOTS:
            self.ledger.begin('final_HOME:'+robot)
            self.connect(robot, None, 'HOME_end', self.backend.homes[robot])
            arm = self.state['robots'][robot]
            if arm['joints_rad'] != self.backend.homes[robot] or arm['holding'] is not None or arm['tool_closed']:
                raise CycleStop('final_HOME_not_verified', 'incomplete')


def evaluate_cycle_v2(candidate, *, definition=None, cycle_backend=None, task_budget=None,
        candidate_budget=None, timing_profile=None, seed=7, progress=print, **unused):
    emit = (lambda text: print(text, flush=True)) if progress is print else progress
    ledger = CycleBudget(task_budget, candidate_budget)
    result = {'schema': 'case2_cycle_evaluation_v2', 'variant': VARIANT, 'evaluation_status': 'incomplete',
        'execution_contract': 'sequential_persistent_v2', 'simulation_complete': False,
        'validation_complete': False, 'motion_feasible': False, 'hardware_timing_validated': False,
        'makespan_s': None, 'cycle_time_s': None, 'seed': seed, 'failure_reasons': [],
        'budget': {'task': asdict(ledger.task), 'candidate': asdict(ledger.candidate)},
        'connections': [], 'events': [], 'inventory_transitions': [], 'final_returns_order': list(ROBOTS)}
    engine = None
    try:
        domain = validate_case2_candidate(candidate, definition)
        result['domain'] = domain
        if domain['in_domain'] is not True or not domain['validation_complete']:
            raise CycleStop('candidate_domain_rejected', 'domain_rejected')
        canonical = domain['candidate']
        from thesis.benchmarks.case2_reachability_preflight_v1 import rejection
        blocked = rejection(canonical, domain, result)
        if blocked is not None:
            result.update(blocked)
            return result
        if any(len(b) != 1 for b in canonical['schedule']['batches']):
            raise CycleStop('v2_requires_explicit_singleton_order', 'incomplete')
        profile = validate_timing_profile(timing_profile or load_timing_profile())
        result['timing_profile'] = profile
        if not profile['validation_complete']:
            raise CycleStop('invalid_timing_profile', 'incomplete')
        result['execution_sha256'] = hashlib.sha256(json.dumps(
            {'variant': VARIANT, 'candidate': canonical, 'timing_profile_sha256': profile['sha256'], 'seed': seed},
            sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()
        if cycle_backend is None:
            from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
            session = PyBulletCycleSession(canonical, ledger)
            result['backend_authority'] = 'PyBullet_DIRECT_sampled_simulation'
        else:
            session = cycle_backend(canonical, ledger)
            result['backend_authority'] = 'injected_validation'
        if emit: emit(VARIANT+' START seed='+str(seed)+' budget='+str(result['budget']))
        with session as backend:
            engine = CycleEngine(backend, backend.initial_state(), ledger, profile['profile'], seed, emit)
            result.update(connections=engine.connections, events=engine.events, inventory_transitions=engine.commits)
            # Initialization is verified once. There is no per-task initialize/reset call.
            for robot in ROBOTS:
                arm = engine.state['robots'][robot]
                if arm['joints_rad'] != backend.homes[robot] or arm['tool_closed'] or arm['holding'] is not None:
                    raise CycleStop('initial_both_HOME_open_empty_required', 'incomplete')
                engine.state = engine.sample(engine.state, robot, None, 'initial_HOME')['state']
            result['initial_state'] = copy.deepcopy(engine.state)
            if engine.state['inventory'] != {pid: 'installed_goal' if pid == 'P0' else 'source' for pid in ('P0', *TASKS)}:
                raise CycleStop('initial_inventory_not_P0_only', 'incomplete')
            for batch in canonical['schedule']['batches']:
                task = batch[0]
                engine.task(task, canonical['allocation'][task])
            if len(engine.commits) != 7 or any(engine.state['inventory'][pid] != 'installed_goal' for pid in TASKS):
                raise CycleStop('seven_release_retreat_commits_required', 'incomplete')
            engine.finish()
            ledger.guard()
            result.update(evaluation_status='pass', simulation_complete=True, validation_complete=True,
                          makespan_s=engine.state['time_s'], cycle_time_s=engine.state['time_s'])
    except CycleStop as exc:
        result['evaluation_status'] = exc.status
        result['failure_reasons'].append(str(exc))
    except Exception as exc:
        result['failure_reasons'].append('cycle_v2_integration_error')
        result['error'] = {'type': type(exc).__name__, 'message': str(exc)}
    finally:
        if engine is not None:
            result['state'] = copy.deepcopy(engine.state)
            result['inventory'] = copy.deepcopy(engine.state['inventory'])
            if hasattr(engine, 'failure'): result['first_failure'] = engine.failure
        result['computation'] = ledger.report()
        if result['evaluation_status'] == 'pass' and result['computation']['wall_time_s'] >= ledger.candidate.max_wall_time_s:
            result.update(evaluation_status='path_search_exhausted', simulation_complete=False,
                          validation_complete=False, makespan_s=None, cycle_time_s=None)
            result['failure_reasons'].append('candidate_wall_budget_including_cleanup')
        if emit: emit(VARIANT+' DONE '+result['evaluation_status']+' '+str(result['computation']))
    return result
