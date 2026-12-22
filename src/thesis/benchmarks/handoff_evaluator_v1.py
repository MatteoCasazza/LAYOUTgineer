"""Versioned opt-in evaluator, common to all proposers; historical code untouched."""
import copy
from pathlib import Path
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_cycle_candidate import validate,fingerprint
from thesis.benchmarks.case2_cycle_actions import _validate_initial_state
from thesis.benchmarks.case2_cycle_v2 import CycleEngine,CycleStop
from thesis.benchmarks.case2_cycle_policy import PortfolioCycleEngine
from thesis.benchmarks.case2_cycle_checkpoint_v2 import file_sha
from thesis.benchmarks import case2_cycle_checkpoint_v2 as store
from thesis.benchmarks.case2_edge_budget import EdgeCycleBudget
from thesis.benchmarks.case2_timing_profile import load_timing_profile,validate_timing_profile
from thesis.benchmarks.case2_work_portfolio import wall_stop
from thesis.benchmarks.handoff_home_v1 import HandoffHomePolicy,VERSION,execute_parking,check_empty_home

class HandoffCase2Evaluator(Case2Evaluator):
    """Explicit opt-in by class; same evaluate(candidate) interface for four methods.

    Requires a v2 checkpoint path. A complete result includes one continuous
    selected-path replay with the remaining candidate budget, never old paths.
    """
    def __init__(self,*,handoff_policy=None,checkpoint_writer=None,boundary_callback=None,**kwargs):
        super().__init__(variant='case2_cycle_v2',**kwargs)
        self.handoff_policy=handoff_policy or HandoffHomePolicy()
        if not isinstance(self.handoff_policy,HandoffHomePolicy):raise TypeError('HandoffHomePolicy required')
        self.writer=checkpoint_writer or store.write;self.boundary_callback=boundary_callback
    def evaluate(self,candidate):
        options=dict(self.options);options.update(self.cycle_options)
        return evaluate_handoff(candidate,seed=self.seed,cycle_backend=self.cycle_backend,
            trajectory_reference=self.trajectory_reference,handoff=self.handoff_policy,writer=self.writer,
            boundary_callback=self.boundary_callback,**options)


def evaluate_handoff(candidate,*,handoff,writer,boundary_callback,definition=None,cycle_backend=None,
        task_budget=None,candidate_budget=None,timing_profile=None,seed=7,progress=None,planning_policy=None,
        checkpoint_path=None,resume=False,stop_requested=None,stop_after_edge=None,checkpoint_format=None,
        trajectory_reference=None,**unused):
    emit=(lambda text:print(text,flush=True)) if progress is print else progress
    if planning_policy is None:
        from thesis.benchmarks.case2_cycle_policy import TaskFrontierPolicy
        planning_policy=TaskFrontierPolicy(refine_place_contact=True)
    ledger=EdgeCycleBudget(task_budget,candidate_budget,edge=planning_policy.edge,stop_requested=stop_requested)
    result={'schema':VERSION+'_evaluation','variant':VERSION,'candidate':copy.deepcopy(candidate),'input_candidate':copy.deepcopy(candidate),
        'seed':seed,'handoff_policy':handoff.descriptor(),'planning_policy':planning_policy.descriptor(),'actions':[],'operations':[],
        'queries':[],'terminal_PLACE_witnesses':[],'release_contact_audits':[],'active_operation':None,'failure_reasons':[],
        'budget':{'edge':vars(ledger.edge),'task':vars(ledger.task),'candidate':vars(ledger.candidate)},
        'evaluation_status':'incomplete','simulation_complete':False,'validation_complete':False,'motion_feasible':False,
        'makespan_s':None,'cycle_time_s':None,'M':None,'A':None,'J':None,'trajectory_reference':None,'planning_mode':'fresh_IK_and_joint_paths'}
    engine=backend=boundary=identity=None;cp=Path(checkpoint_path) if checkpoint_path is not None else None;completed=False
    try:
        if cp is None or checkpoint_format not in (None,'v2') or stop_after_edge is not None or trajectory_reference is not None:
            raise ValueError('handoff_requires_v2_checkpoint_and_fresh_complete_action_search')
        original,_,domain=validate(candidate,definition)
        result.update(input_candidate=original,input_candidate_sha256=fingerprint(original),domain=domain)
        from thesis.benchmarks.case2_reachability_preflight_v1 import rejection
        blocked=rejection(original,domain,result)
        if blocked is not None:result.update(blocked);return result
        canonical,decisions,inserted=handoff.compile(original);canonical,projected,_=validate(canonical,definition)
        result.update(candidate=canonical,candidate_sha256=fingerprint(canonical),handoff_decisions=decisions)
        profile=validate_timing_profile(timing_profile or load_timing_profile())
        if not profile['validation_complete']:raise ValueError('invalid_timing_profile')
        result['timing_profile']=profile
        identity=store.identity(canonical,domain,profile,seed,result['planning_policy'],ledger,cycle_backend)
        identity.update(execution_contract=handoff.descriptor(),input_candidate_sha256=fingerprint(original))
        for name in ('handoff_home_v1.py','handoff_evaluator_v1.py','handoff_replay_v1.py'):
            path=Path(__file__).with_name(name);identity['runtime_sha256'][str(path)]=file_sha(path)
        if resume:
            boundary=store.read(cp,identity,canonical['schedule']['actions']);used=boundary['consumed']
            ledger.total.update({k:used[k] for k in ledger.total});ledger.started-=used['wall_time_s']
            result['resumed_from_action_index']=boundary['next_action_index']
        elif cp.exists():raise ValueError('checkpoint_exists_requires_explicit_resume')
        if cycle_backend is None:
            from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
            session=GeneralCycleSession(projected,ledger,result)
            result['backend_authority']='PyBullet_DIRECT_sampled_simulation'
        else:session=cycle_backend(projected,ledger);result['backend_authority']='injected_validation'
        with session as backend:
            state=copy.deepcopy(boundary['state']) if boundary else backend.initial_state()
            engine=PortfolioCycleEngine(backend,state,ledger,profile['profile'],seed,emit,policy=planning_policy)
            if boundary:store.restore(boundary,engine,result)
            else:_validate_initial_state(state,backend)
            for robot in ('UR5e','Fanuc'):
                if boundary is None:check_empty_home(engine,robot)
                engine.state=engine.sample(engine.state,robot,None,'resume_boundary' if boundary else 'initial_HOME')['state']
            result['initial_state']=copy.deepcopy(engine.state)
            actions=canonical['schedule']['actions'];cursor=boundary['next_action_index'] if boundary else 0
            by_task={d['next_task']:d for d in decisions}
            if boundary is None:store.capture(engine,result,identity,0,actions)
            for index in range(cursor,len(actions)):
                action=actions[index];ledger.begin(action['id']);ledger.guard();start=copy.deepcopy(engine.state);cost=ledger.report()
                row={'id':action['id'],'kind':action['kind'],'status':'running','start_time_s':start['time_s'],
                    'handoff':action['id'] in inserted,'incoming_state_sha256':fingerprint(start)};result['actions'].append(row)
                if emit:emit('ACTION '+action['id']+' START '+str(cost))
                if action['kind']=='task':
                    decision=by_task.get(action['task'])
                    if decision:check_empty_home(engine,decision['from_robot'])
                    engine.task(action['task'],canonical['allocation'][action['task']])
                else:row['execution']=execute_parking(engine,action,handoff=action['id'] in inserted)
                row.update(status='pass',end_time_s=engine.state['time_s'],duration_s=engine.state['time_s']-start['time_s'],
                    cost={k:ledger.report()[k]-cost[k] for k in cost},outgoing_state_sha256=fingerprint(engine.state))
                boundary=store.capture(engine,result,identity,index+1,actions)
                boundary['_metadata']={'schema':VERSION+'_lineage','input_candidate_sha256':fingerprint(original),'handoff_policy':handoff.descriptor()}
                writer(cp,boundary);store.read(cp,identity,actions)
                if boundary_callback:boundary_callback(cp,action,row)
                if emit:emit('ACTION '+action['id']+' PASS duration_s='+str(row['duration_s']))
            if len(engine.commits)!=7 or any(v!='installed_goal' for v in engine.state['inventory'].values()):raise CycleStop('seven_verified_commits_required','incomplete')
            for robot in ('UR5e','Fanuc'):check_empty_home(engine,robot)
            ledger.guard();completed=True;result['evaluation_status']='complete_pending_continuous_replay'
    except CycleStop as exc:
        result.update(evaluation_status='search_inconclusive' if exc.status in ('timeout','path_search_exhausted') or wall_stop(exc) else exc.status,
            physical_stop_status=exc.status);result['failure_reasons'].append(str(exc))
    except (ValueError,TypeError,KeyError) as exc:
        result['evaluation_status']='configuration_error';result['failure_reasons'].append(str(exc))
    except Exception as exc:
        result.update(evaluation_status='infrastructure_error',error={'type':type(exc).__name__,'message':str(exc)})
    finally:
        if boundary is not None and cp is not None and cp.exists():
            boundary['consumed']=ledger.report();writer(cp,boundary)
            result['checkpoint']={'path':str(cp),'next_action_index':boundary['next_action_index'],'schema':store.SCHEMA}
        if engine:
            result.update(state=copy.deepcopy(engine.state),connections=engine.connections,events=engine.events,
                inventory_transitions=engine.commits,branch_portfolios=engine.portfolios,timeline=engine.timeline)
            for row in result['actions']:
                if row['status']=='running':row.update(status=result['evaluation_status'],end_time_s=engine.state['time_s'])
        if backend is not None and hasattr(backend,'resolver'):result.update(CAD=backend.resolver.stats(),CAD_ambiguities=backend.resolver.ambiguities)
        result['computation']=ledger.report();result['edge_costs']=ledger.edge_rows();result['budget_stops']=ledger.exhaustions
    if completed:
        from thesis.benchmarks.handoff_replay_v1 import replay_selected
        result['continuous_replay']=replay_selected(cp,canonical,profile['profile'],seed,ledger.task,ledger.candidate,ledger.edge,
            result['computation'],cycle_backend=cycle_backend,progress=emit,stop_requested=stop_requested)
        replay=result['continuous_replay']
        if replay['status']=='pass':
            from thesis.experiments.case2_pilot_v1 import area,M0,A0
            M=replay['state']['time_s'];A=area(original['layout'])['area_m2'];J=.5*M/M0+.5*A/A0
            result.update(evaluation_status='pass',simulation_complete=True,validation_complete=True,motion_feasible=cycle_backend is None,
                makespan_s=M,cycle_time_s=M,M=M,A=A,J=J)
        else:result.update(evaluation_status=replay['status'],failure_reasons=result['failure_reasons']+[replay.get('reason','continuous_replay_failed')])
    return result
