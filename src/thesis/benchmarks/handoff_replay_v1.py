"""Continuous one-scene verification for the opt-in handoff protocol."""
import copy
import json
from thesis.benchmarks import case2_cycle_checkpoint_v2 as store
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks.case2_cycle_v2 import CycleEngine,CycleStop,STAGES
from thesis.benchmarks.case2_edge_budget import EdgeCycleBudget
from thesis.benchmarks.case2_work_portfolio import wall_stop


def equal(a,b,label):
    if a!=b:raise ValueError('handoff_chain_discontinuity:'+label)


def selected_operations(checkpoint,candidate):
    header=json.loads(checkpoint.read_bytes())['payload'];p=store.read(checkpoint,header['identity'],candidate['schedule']['actions'])
    if p['next_action_index']!=len(candidate['schedule']['actions']):raise ValueError('handoff_chain_incomplete')
    operations=[];last=None;initial=None;boundaries=[]
    for action,ref in zip(candidate['schedule']['actions'],p['evidence']):
        obj=json.loads(store._verify(checkpoint,ref).read_bytes());h=obj['history']
        connections=[x['value'] for x in h['connections']];events=[x['value'] for x in h['events']];commits=[x['value'] for x in h['inventory_transitions']]
        row=h['actions'][0]['value']
        if row.get('execution')=='already_HOME_checked_no_motion':
            if connections or action['kind']!='parking' or row['duration_s']!=0:raise ValueError('handoff_noop_has_motion')
            operations.append({'action':action['id'],'kind':'check_HOME','robot':action['robot'],'task':None,'anchor':copy.deepcopy(last)})
        else:
            if [c['to'] for c in connections]!=(list(STAGES) if action['kind']=='task' else [action['id']]):raise ValueError('handoff_chain_waypoint_order')
            for c in connections:
                first=c['replay'][0]['samples'][0]['state']
                if initial is None:initial=copy.deepcopy(first)
                if last is not None:equal(last,first,'motion_start')
                previous=c['from_joints_rad'];legs=[]
                for leg in c['replay']:
                    samples=leg['samples'];qs=[q['state']['robots'][c['robot']]['joints_rad'] for q in samples]
                    equal(previous,qs[0],'joint_start')
                    if len(qs)<2 or any(q['status']!='pass' for q in samples):raise ValueError('handoff_source_replay_not_pass')
                    legs.append({'segment_ok':True,'samples':[{'joints_rad':q,'alpha':i/(len(qs)-1),'collision_free':True} for i,q in enumerate(qs)]})
                    previous=qs[-1]
                equal(previous,c['target_joints_rad'],'joint_target')
                end=copy.deepcopy(c['replay'][-1]['samples'][-1]['state']);end['robots'][c['robot']]['stage']=c['to']
                operations.append({'action':action['id'],'kind':'motion','robot':c['robot'],'task':c['task'],'stage':c['to'],'legs':legs,'anchor':end})
                last=end
                if c['to'] in ('grasp','place'):
                    event=next(e for e in events if e['event']==('grasp' if c['to']=='grasp' else 'release'))
                    equal(last,event['before'],'event_before');last=copy.deepcopy(event['after'])
                    operations.append({'action':action['id'],'kind':event['event'],'robot':event['robot'],'task':event['task'],'anchor':last})
        if action['kind']=='task':
            if len(commits)!=1:raise ValueError('handoff_chain_commit_count')
            expected=copy.deepcopy(last);expected['inventory'][action['task']]='installed_goal';equal(expected,commits[0]['state'],'commit')
            last=copy.deepcopy(commits[0]['state'])
            operations.append({'action':action['id'],'kind':'commit','robot':candidate['allocation'][action['task']]['robot'],'task':action['task'],'anchor':last})
        if fingerprint(last)!=row['outgoing_state_sha256']:raise ValueError('handoff_boundary_hash')
        boundaries.append({'action':action['id'],'clock_s':last['time_s'],'state_sha256':fingerprint(last)})
    equal(last,p['state'],'final_checkpoint')
    if initial['time_s']!=0:raise ValueError('handoff_replay_requires_cold_chain')
    return initial,last,operations,boundaries


def replay_selected(checkpoint,candidate,profile,seed,task_budget,candidate_budget,edge_budget,prior_consumed,
        *,cycle_backend=None,progress=None,stop_requested=None):
    report={'schema':'case2_handoff_home_v1_continuous_replay','candidate':candidate,'queries':[],'terminal_PLACE_witnesses':[],
        'release_contact_audits':[],'active_operation':None,'operations':[],'status':'incomplete','M':None,'A':None,'J':None,
        'scene_count':0,'initial_state_calls':0,'IK_calls':0,'search_calls':0,'prior_consumed':prior_consumed}
    ledger=EdgeCycleBudget(task_budget,candidate_budget,edge=edge_budget,stop_requested=stop_requested)
    ledger.total.update({k:prior_consumed[k] for k in ledger.total});ledger.started-=prior_consumed['wall_time_s']
    owner=backend=None
    try:
        initial,final,operations,boundaries=selected_operations(checkpoint,candidate)
        report['source_boundaries']=boundaries;report['source_checkpoint_sha256']=store.file_sha(checkpoint)
        from thesis.benchmarks.case2_cycle_candidate import validate
        _,projected,_=validate(candidate)
        if cycle_backend is None:
            from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
            session=GeneralCycleSession(projected,ledger,report)
        else:session=cycle_backend(projected,ledger)
        with session as backend:
            report['scene_count']+=1;actual=backend.initial_state();report['initial_state_calls']+=1;equal(initial,actual,'cold_state')
            owner=CycleEngine(backend,actual,ledger,profile,seed,progress)
            for robot in ('UR5e','Fanuc'):owner.state=owner.sample(owner.state,robot,None,'initial_HOME')['state']
            def recorded_plan(state,robot,task,stage,target,view,**kw):
                if (robot,task,stage)!=(op['robot'],op['task'],op['stage']):raise ValueError('handoff_replay_scope')
                equal(state['robots'][robot]['joints_rad'],op['legs'][0]['samples'][0]['joints_rad'],'recorded_start')
                equal(target,op['legs'][-1]['samples'][-1]['joints_rad'],'recorded_target')
                for _ in op['legs']:view.charge('segments')
                return {'status':'pass','reason':'own_selected_paths_fresh_continuous_collision_replay','legs':op['legs']}
            backend.plan=recorded_plan
            backend.candidates=lambda *a,**kw:(_ for _ in ()).throw(AssertionError('no_IK_in_continuous_replay'))
            previous=None
            for index,op in enumerate(operations):
                if previous!=op['action']:ledger.begin(op['action']);previous=op['action']
                report['active_operation']=index
                if progress:progress('CONTINUOUS '+str(index)+' '+op['action']+' '+op['kind'])
                if op['kind']=='motion':
                    ledger.begin_edge(op['action']+':'+op['stage']);owner.connect(op['robot'],op['task'],op['stage'],op['legs'][-1]['samples'][-1]['joints_rad'])
                elif op['kind']=='commit':owner.commit_task(op['task'],op['robot'])
                elif op['kind']=='check_HOME':
                    if owner.state['robots'][op['robot']]['joints_rad']!=backend.homes[op['robot']]:raise ValueError('handoff_noop_not_HOME')
                    for robot in ('UR5e','Fanuc'):owner.sample(owner.state,robot,None,'handoff_already_HOME')
                else:owner.event(op['task'],op['robot'],op['kind'])
                equal(op['anchor'],owner.state,'continuous_anchor:'+str(index))
                report['operations'].append({'index':index,'action':op['action'],'kind':op['kind'],'status':'pass','clock_s':owner.state['time_s']})
            equal(final,owner.state,'continuous_final')
            if any(v!='installed_goal' for v in owner.state['inventory'].values()):raise ValueError('handoff_replay_inventory')
            for robot,arm in owner.state['robots'].items():
                if arm['joints_rad']!=backend.homes[robot] or arm['holding'] is not None or arm['tool_closed']:raise ValueError('handoff_replay_final_HOME')
            ledger.guard();report['status']='pass'
    except CycleStop as exc:
        report.update(status='search_inconclusive' if exc.status in ('timeout','path_search_exhausted') or wall_stop(exc) else exc.status,reason=str(exc))
    except Exception as exc:report.update(status='infrastructure_error',reason=str(exc),error={'type':type(exc).__name__,'message':str(exc)})
    finally:
        if owner:report.update(state=copy.deepcopy(owner.state),events=owner.events,connections=owner.connections,inventory_transitions=owner.commits)
        if backend is not None and hasattr(backend,'resolver'):report['CAD']=backend.resolver.stats()
        report['computation']=ledger.report();report['new_computation']={k:report['computation'][k]-v for k,v in prior_consumed.items()}
        if report['computation']['wall_time_s']>=candidate_budget.max_wall_time_s and report['status']=='pass':
            report.update(status='search_inconclusive',reason='candidate_wall_budget_including_replay_cleanup')
    return report
