"""General persistent evaluator for explicit v2 actions, with no implicit HOME."""
import copy
from dataclasses import asdict
from pathlib import Path
import hashlib
import json

from thesis.benchmarks.case2_candidate import ROBOTS, TASKS
from thesis.benchmarks.case2_cycle_candidate import validate, fingerprint
from thesis.benchmarks.case2_cycle_v2 import CycleBudget, CycleEngine, CycleStop
from thesis.benchmarks.case2_timing_profile import load_timing_profile, validate_timing_profile

ROOT = Path(__file__).resolve().parents[3]


def physical(state):
    return {'robots': {r: {k: a[k] for k in ('joints_rad', 'holding', 'tool_closed')}
                       for r, a in state['robots'].items()},
            'parts': {p: {k: a[k] for k in ('phase', 'holder', 'attachment', 'world_transform')}
                      for p, a in state['parts'].items()}, 'inventory': state['inventory']}


class ReferenceProposals:
    """Explicit immutable proposal bundle. Never a certificate or checkpoint restore."""
    def __init__(self, descriptor, candidate, profile, seed):
        if set(descriptor) != {'path', 'sha256'}:
            raise ValueError('reference_path_and_sha256_required')
        path = Path(descriptor['path'])
        path = path if path.is_absolute() else ROOT/path
        raw = path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != descriptor['sha256']:
            raise ValueError('reference_bundle_hash_mismatch')
        self.data = json.loads(raw)
        if (self.data['schema'] != 'case2_cycle_proposals_v1'
            or self.data['candidate_sha256'] != fingerprint(candidate)
            or self.data['timing_profile_sha256'] != profile['sha256'] or self.data['seed'] != seed):
            raise ValueError('reference_identity_mismatch_requires_fresh_IK_and_paths')
        self.validate_inputs()
        ids = [a['id'] for a in candidate['schedule']['actions']]
        if list(self.data['actions']) != ids:
            raise ValueError('reference_action_order_mismatch')

    def validate_inputs(self):
        for name, sha in self.data['input_sha256'].items():
            if hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != sha:
                raise ValueError('reference_input_hash_mismatch:'+name)

    def execute(self, action, engine, backend, report):
        for operation in self.data['actions'][action['id']]:
            robot, task, kind = operation['robot'], operation['task'], operation['kind']
            if action['kind'] == 'task':
                if task != action['task'] or robot != report['candidate']['allocation'][task]['robot']:
                    raise CycleStop('reference_task_assignment_mismatch', 'incomplete')
            elif kind != 'motion' or task is not None or robot != action['robot']:
                raise CycleStop('reference_parking_operation_mismatch', 'incomplete')
            report['active_operation'] = len(report['operations'])
            if kind == 'motion':
                original = backend.plan
                def plan(state, r, t, stage, target, ledger, **kwargs):
                    legs = operation['legs']
                    if legs[0]['samples'][0]['joints_rad'] != state['robots'][r]['joints_rad']:
                        raise CycleStop('recorded_path_discontinuity', 'incomplete')
                    if legs[-1]['samples'][-1]['joints_rad'] != target:
                        raise CycleStop('recorded_target_discontinuity', 'incomplete')
                    return {'status': 'pass', 'reason': 'explicit_reference_proposal_revalidated', 'legs': legs}
                backend.plan = plan
                try:
                    engine.connect(robot, task, operation['stage'], operation['legs'][-1]['samples'][-1]['joints_rad'])
                finally:
                    backend.plan = original
            elif kind == 'commit': engine.commit_task(task, robot)
            elif kind in ('grasp', 'release'): engine.event(task, robot, kind)
            else: raise CycleStop('unknown_reference_operation', 'incomplete')
            if operation.get('anchor') is not None and physical(engine.state) != physical(operation['anchor']):
                raise CycleStop('runtime_checkpoint_discontinuity', 'incomplete')
            report['operations'].append({'action': action['id'], 'kind': kind, 'task': task,
                'stage': operation.get('stage'), 'status': 'pass', 'time_s': engine.state['time_s']})


def evaluate_actions(candidate, *, definition=None, cycle_backend=None, task_budget=None,
        candidate_budget=None, timing_profile=None, seed=7, progress=print,
        trajectory_reference=None, planning_policy=None, checkpoint_path=None, resume=False,
        stop_requested=None, stop_after_edge=None, checkpoint_format=None, **unused):
    ledger, engine, backend = CycleBudget(task_budget, candidate_budget), None, None
    if planning_policy is not None:
        from thesis.benchmarks.case2_cycle_policy import BranchPortfolioPolicy, WorkPortfolioPolicy, GraspFrontierPolicy, TaskFrontierPolicy
        from thesis.benchmarks.case2_edge_budget import EdgeCycleBudget
        if not isinstance(planning_policy, (BranchPortfolioPolicy, WorkPortfolioPolicy)): raise TypeError('Cycle portfolio policy required')
        ledger = EdgeCycleBudget(task_budget, candidate_budget, edge=planning_policy.edge,
                                 stop_requested=stop_requested)
    boundary, checkpoint_identity, checkpoint_writable = None, None, False
    emit = (lambda s: print(s, flush=True)) if progress is print else progress
    result = {'schema': 'case2_cycle_action_evaluation_v2', 'variant': 'case2_cycle_v2',
        'execution_contract': 'explicit_actions_persistent_v2', 'evaluation_status': 'incomplete',
        'candidate': copy.deepcopy(candidate), 'seed': seed, 'actions': [], 'operations': [],
        'queries': [], 'terminal_PLACE_witnesses': [], 'release_contact_audits': [],
        'active_operation': None, 'failure_reasons': [], 'makespan_s': None, 'cycle_time_s': None,
        'simulation_complete': False, 'validation_complete': False, 'motion_feasible': False,
        'hardware_timing_validated': False, 'budget': {'task': asdict(ledger.task), 'candidate': asdict(ledger.candidate)},
        'trajectory_reference': copy.deepcopy(trajectory_reference)}
    result['planning_policy'] = planning_policy.descriptor() if planning_policy else {'version':'sequential_branches_v1'}
    try:
        allowed_stop = ('P1','grasp') if planning_policy is not None and isinstance(planning_policy,GraspFrontierPolicy) else ('P1','pre_grasp')
        if (planning_policy is not None and isinstance(planning_policy,TaskFrontierPolicy) and stop_after_edge is not None
            or resume and checkpoint_path is None or stop_after_edge is not None and
            (stop_after_edge != allowed_stop or resume or planning_policy is None)):
            raise ValueError('invalid_resume_or_edge_only_diagnostic_options')
        if trajectory_reference is not None and (planning_policy is not None or checkpoint_path is not None):
            raise ValueError('fresh_policy_and_checkpoint_mode_forbid_reference_proposals')
        canonical, projected, domain = validate(candidate, definition)
        result.update(candidate=canonical, candidate_sha256=fingerprint(canonical), domain=domain)
        from thesis.benchmarks.case2_reachability_preflight_v1 import rejection
        blocked = rejection(canonical, domain, result)
        if blocked is not None:
            result.update(blocked)
            return result
        profile = validate_timing_profile(timing_profile or load_timing_profile())
        if not profile['validation_complete']: raise ValueError('invalid_timing_profile')
        result['timing_profile'] = profile
        if checkpoint_path is not None:
            if checkpoint_format not in (None,'v1','v2'):raise ValueError('unknown_checkpoint_format')
            if checkpoint_format=='v2':
                from thesis.benchmarks import case2_cycle_checkpoint_v2 as checkpoints
                result['checkpoint_format']='v2'
            else:
                from thesis.benchmarks import case2_cycle_checkpoint as checkpoints
            checkpoint_identity = checkpoints.identity(canonical, domain, profile, seed,
                result['planning_policy'], ledger, cycle_backend)
            if resume:
                boundary = checkpoints.read(checkpoint_path, checkpoint_identity, canonical['schedule']['actions'])
                consumed = boundary['consumed']
                ledger.total.update({k:consumed[k] for k in ledger.total})
                ledger.started -= consumed['wall_time_s']
                result['resumed_from_action_index'] = boundary['next_action_index']
            elif Path(checkpoint_path).exists():
                raise ValueError('checkpoint_exists_requires_explicit_resume')
        reference = ReferenceProposals(trajectory_reference, canonical, profile, seed) if trajectory_reference else None
        result['planning_mode'] = 'explicit_identity_bound_reference_proposals' if reference else 'fresh_IK_and_joint_paths'
        if cycle_backend is None:
            from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
            session = GeneralCycleSession(projected, ledger, result)
            result['backend_authority'] = 'PyBullet_DIRECT_sampled_simulation'
        else:
            session = cycle_backend(projected, ledger)
            result['backend_authority'] = 'injected_validation'
        with session as backend:
            state = copy.deepcopy(boundary['state']) if boundary else backend.initial_state()
            if planning_policy is not None:
                from thesis.benchmarks.case2_cycle_policy import PortfolioCycleEngine
                engine = PortfolioCycleEngine(backend, state, ledger, profile['profile'], seed, emit,
                    policy=planning_policy, stop_after_edge=stop_after_edge)
            else:
                engine = CycleEngine(backend, state, ledger, profile['profile'], seed, emit)
            if boundary:
                checkpoints.restore(boundary, engine, result)
            else:
                _validate_initial_state(state, backend)
            if reference and physical(state) != physical(reference.data['initial_state']):
                raise CycleStop('initial_state_discontinuity', 'incomplete')
            for robot in ROBOTS:
                arm = state['robots'][robot]
                if not boundary and (arm['joints_rad'] != backend.homes[robot] or arm['holding'] is not None or arm['tool_closed']):
                    raise CycleStop('initial_both_HOME_open_empty_required', 'incomplete')
                engine.state = engine.sample(engine.state, robot, None, 'resume_boundary' if boundary else 'initial_HOME')['state']
            result['initial_state'] = copy.deepcopy(engine.state)
            if boundary is not None: checkpoint_writable = True
            actions = canonical['schedule']['actions']
            next_index = boundary['next_action_index'] if boundary else 0
            if checkpoint_path is not None and boundary is None:
                boundary = checkpoints.capture(engine, result, checkpoint_identity, 0, actions)
                if planning_policy is None or not isinstance(planning_policy,TaskFrontierPolicy):
                    checkpoints.write(checkpoint_path, boundary)
                    checkpoint_writable = True
            for action_index in range(next_index, len(actions)):
                action = actions[action_index]
                ledger.begin(action['id']); start, cost = engine.state['time_s'], ledger.report()
                if stop_requested and stop_requested(): raise CycleStop('requested_interruption','execution_interrupted')
                row = {'id': action['id'], 'kind': action['kind'], 'start_time_s': start, 'status': 'running'}
                result['actions'].append(row)
                if emit: emit('ACTION '+action['id']+' START '+str(cost))
                if action['kind'] == 'parking':
                    arm = engine.state['robots'][action['robot']]
                    if arm['holding'] is not None or arm['tool_closed']:
                        raise CycleStop('parking_requires_empty_tool_off', 'incomplete')
                if reference: reference.execute(action, engine, backend, result)
                elif action['kind'] == 'task': engine.task(action['task'], canonical['allocation'][action['task']])
                else: engine.connect(action['robot'], None, action['id'], backend.homes[action['robot']])
                if action['kind'] == 'parking' and engine.state['robots'][action['robot']]['joints_rad'] != backend.homes[action['robot']]:
                    raise CycleStop('explicit_parking_HOME_not_reached', 'incomplete')
                row.update(status='pass', end_time_s=engine.state['time_s'], duration_s=engine.state['time_s']-start,
                    cost={k: ledger.report()[k]-cost[k] for k in cost})
                if checkpoint_path is not None:
                    boundary = checkpoints.capture(engine, result, checkpoint_identity, action_index+1, actions)
                    checkpoints.write(checkpoint_path, boundary)
                    checkpoint_writable = True
                if emit: emit('ACTION '+action['id']+' PASS duration_s='+str(row['duration_s']))
            if len(engine.commits) != 7 or any(v != 'installed_goal' for v in engine.state['inventory'].values()):
                raise CycleStop('seven_verified_commits_required', 'incomplete')
            for robot in ROBOTS:
                arm = engine.state['robots'][robot]
                if arm['joints_rad'] != backend.homes[robot] or arm['holding'] is not None or arm['tool_closed']:
                    raise CycleStop('final_HOME_missing_explicit_parking:'+robot, 'incomplete')
            if reference and physical(engine.state) != physical(reference.data['final_state']):
                raise CycleStop('final_state_discontinuity', 'incomplete')
            if reference:
                reference.validate_inputs()
                result['protected_inputs_unchanged'] = True
            ledger.guard()
            result.update(evaluation_status='pass', simulation_complete=True, validation_complete=True,
                makespan_s=engine.state['time_s'], cycle_time_s=engine.state['time_s'])
    except CycleStop as exc:
        from thesis.benchmarks.case2_work_portfolio import VERSION as WORK_VERSION, wall_stop
        from thesis.benchmarks.case2_grasp_frontier import VERSION as FRONTIER_VERSION
        from thesis.benchmarks.case2_task_frontier import VERSION as TASK_FRONTIER_VERSION
        timed_out=result['planning_policy']['version'] in (WORK_VERSION,FRONTIER_VERSION,TASK_FRONTIER_VERSION,'case2_task_frontier_v1') and (exc.status=='timeout' or wall_stop(exc))
        result['evaluation_status'] = 'timeout' if timed_out else exc.status
        if timed_out:result['completion']='incomplete'
        result['failure_reasons'].append(str(exc))
    except (ValueError, TypeError, KeyError) as exc:
        result['evaluation_status'] = 'configuration_error'; result['failure_reasons'].append(str(exc))
    except Exception as exc:
        result['failure_reasons'].append('cycle_v2_action_integration_error')
        result['error'] = {'type': type(exc).__name__, 'message': str(exc)}
    finally:
        if checkpoint_path is not None and boundary is not None and checkpoint_writable:
            # Keep the last completed boundary; account also for aborted work.
            boundary['consumed'] = ledger.report()
            checkpoints.write(checkpoint_path, boundary)
            result['checkpoint'] = {'path':str(checkpoint_path), 'next_action_index':boundary['next_action_index'],
                'schema':checkpoints.SCHEMA, 'interrupted_edge_restart':'from start of incomplete action'}
        if engine is not None:
            result.update(state=engine.state, inventory=engine.state['inventory'], connections=engine.connections,
                events=engine.events, inventory_transitions=engine.commits)
            if hasattr(engine, 'failure'): result['first_failure'] = engine.failure
            if hasattr(engine, 'portfolios'): result['branch_portfolios'] = engine.portfolios
        if planning_policy is not None:
            result['edge_costs'], result['budget_stops'] = ledger.edge_rows(), ledger.exhaustions
        if backend is not None and hasattr(backend, 'resolver'):
            result.update(CAD=backend.resolver.stats(), CAD_ambiguities=backend.resolver.ambiguities)
            result['CAD_timeouts'] = [{'pair': list(k[:2]), 'CAD': v} for k,v in backend.resolver.cache.items()
                                    if 'TimeoutError' in str(v.get('unresolved_reason'))]
        result['computation'] = ledger.report()
        completed_result=result['evaluation_status']=='pass' or (
            result['planning_policy']['version'] in ('case2_branch_work_portfolio_v2','case2_grasp_frontier_v1','case2_task_frontier_v1','case2_task_frontier_v2')
            and result['evaluation_status'].startswith('diagnostic_') and result['evaluation_status'].endswith('_pass'))
        if result['computation']['wall_time_s'] >= ledger.candidate.max_wall_time_s and completed_result:
            result.update(evaluation_status='timeout' if result['planning_policy']['version'] in ('case2_branch_work_portfolio_v2','case2_grasp_frontier_v1','case2_task_frontier_v1','case2_task_frontier_v2') else 'path_search_exhausted', simulation_complete=False,
                          validation_complete=False, makespan_s=None, cycle_time_s=None)
            if result['evaluation_status']=='timeout':result['completion']='incomplete'
            result['failure_reasons'].append('candidate_wall_budget_including_cleanup')
        for row in result['actions']:
            if row['status'] == 'running': row.update(status=result['evaluation_status'], end_time_s=engine.state['time_s'])
    return result


def _validate_initial_state(state, backend):
    if state['time_s'] != 0. or state['inventory'] != {p:'installed_goal' if p == 'P0' else 'source' for p in ('P0', *TASKS)}:
        raise CycleStop('initial_inventory_or_time', 'incomplete')
