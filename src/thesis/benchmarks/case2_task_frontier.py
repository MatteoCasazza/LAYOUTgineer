"""Task-wide speculative states; only checked paths, replay and events create nodes."""
import copy
from contextlib import contextmanager

from thesis.benchmarks.case2_cycle_v2 import CycleEngine, CycleStop, STAGES
from thesis.benchmarks.case2_work_portfolio import WorkVisitLedger, wall_stop
from thesis.benchmarks.case2_exact_edge_cache import ExactEdgeCache

LEGACY_VERSION='case2_task_frontier_v1'
VERSION='case2_task_frontier_v2'
BRANCH_FIELDS=('probes','nominal_lip_contact','actual_task')


class PhaseLedger:
    """Persistent work/active-wall caps per waypoint across ALL task alternatives."""
    def __init__(self,parent,budget,stage):
        self.parent,self.budget,self.stage=parent,budget,stage
        self.used=dict.fromkeys(parent.total,0);self.elapsed=0.;self.started=None
    def __getattr__(self,name):return getattr(self.parent,name)
    def wall(self):return self.elapsed+(self.clock()-self.started if self.started is not None else 0.)
    @contextmanager
    def active(self):
        self.started=self.clock()
        try:yield self
        finally:self.elapsed+=self.clock()-self.started;self.started=None
    def guard(self):
        self.parent.guard()
        if self.wall()>=self.budget.max_wall_time_s:raise CycleStop('phase_max_wall_time_s:'+self.stage,'timeout')
    def charge(self,name):
        self.guard()
        if self.used[name]>=getattr(self.budget,'max_'+name):raise CycleStop('phase_max_'+name+':'+self.stage)
        self.parent.charge(name);self.used[name]+=1
    def residual(self):
        self.guard();r=self.parent.residual()
        r['max_wall_time_s']=min(r['max_wall_time_s'],self.budget.max_wall_time_s-self.wall())
        for k,v in self.used.items():r['max_'+k]=min(r['max_'+k],getattr(self.budget,'max_'+k)-v)
        return r
    def report_phase(self):return {**self.used,'wall_time_s':self.wall()}


def backend_state(backend):
    return {k:copy.deepcopy(getattr(backend,k)) for k in BRANCH_FIELDS if hasattr(backend,k)}


def restore_backend(backend,state,aux):
    for k,v in aux.items():setattr(backend,k,copy.deepcopy(v))
    backend.apply(copy.deepcopy(state))


def run_task_frontier(owner,task,robot):
    policy=owner.policy;backend=owner.backend;ledger=owner.ledger;clock=ledger.clock
    ledger.close_edge()  # This policy owns persistent phase scopes, never reset per visit.
    initial=copy.deepcopy(owner.state);initial_aux=backend_state(backend)
    phases={s:getattr(owner,'phase_factory',PhaseLedger)(ledger,policy.edge,s) for s in STAGES}
    modern=policy.version==VERSION
    service={s:{'direct_visits_since_RRT':0,'direct_checks_since_RRT':0,'RRT_visits':0,
                'RRT_checks':0,'RRT_proposals':0,'RRT_expansions':0} for s in STAGES}
    cache=ExactEdgeCache({'backend':type(backend).__module__+'.'+type(backend).__qualname__,
        'candidate':getattr(backend,'candidate',None),'scene':getattr(backend,'scene',None),
        'goals':backend.goals,'homes':backend.homes,'tool':getattr(backend,'tool',None),
        'proxy':getattr(backend,'proxy',None),'tasks':getattr(backend,'tasks',None),
        'inputs':getattr(backend,'report',{}).get('domain',{}).get('input_sha256'),
        'policy':policy.descriptor(),'timing':owner.profile}) if modern else None
    report={'schema':policy.version,'task':task,'robot':robot,'seed':owner.seed,'status':'incomplete',
        'completion':'incomplete','reason':None,'nodes':[],'visits':[],
        'selected_node_ids':None,'phase_costs':{},'deterministic_work_exhausted':False,
        'ranking':'direct: deepest verified node then node ID/candidate rank; '
                  'RRT: round then oldest node ID/candidate rank',
        'state_semantics':'speculative verified/replayed task prefixes; owner remains task boundary until selection'}
    if modern:
        report['ranking']='bounded direct bursts per phase; forced RRT after visit/check quota; stable round/node/rank'
        report['service']=service;report['edge_cache']=cache.stats
    owner.portfolios.append({'robot':robot,'task':task,'stage':'task_frontier','search':report})
    begun=clock();cost0=dict(ledger.total);jobs=[]
    node={'id':0,'parent':None,'depth':0,'state':copy.deepcopy(initial),'backend_state':initial_aux,
          'path':[],'candidate_options':None,'via':None}
    report['nodes'].append(node)
    def emit(kind,**row):owner.emit(kind+' '+str(row))
    @contextmanager
    def context(node,view,operation):
        holders=[h for h in (backend,getattr(backend,'resolver',None)) if h is not None and hasattr(h,'ledger')]
        previous=[(h,h.ledger) for h in holders]
        old_op=backend.report.get('active_operation') if hasattr(backend,'report') else None
        for h in holders:h.ledger=view
        if hasattr(backend,'report'):backend.report['active_operation']=operation
        try:
            restore_backend(backend,node['state'],node['backend_state']);yield
        finally:
            for h,v in previous:h.ledger=v
            if hasattr(backend,'report'):backend.report['active_operation']=old_op
            restore_backend(backend,initial,initial_aux)
    def child_engine(node,view):
        return CycleEngine(backend,node['state'],view,owner.profile,owner.seed,owner.progress)
    def prepare(node):
        stage=STAGES[node['depth']];view=phases[stage];t=clock();before=dict(ledger.total)
        with view.active(),context(node,view,{'kind':'task_frontier_IK','task':task,'node':node['id'],'stage':stage}):
            options=backend.candidates(node['state'],robot,task,stage,view);view.guard()
        node['candidate_options']=[{**c,'id':c.get('id',i)} for i,c in enumerate(options)]
        node['IK_cost']={k:ledger.total[k]-v for k,v in before.items()};node['IK_wall_time_s']=clock()-t
        jobs.extend((0,node['id'],i) for i in range(len(options)))
        log_started=clock()
        emit('task_frontier_node',node=node['id'],depth=node['depth'],stage=stage,candidates=len(options))
        view.elapsed+=clock()-log_started
        view.guard()
    def visit(node,index,round_index):
        stage=STAGES[node['depth']];phase=phases[stage];candidate=node['candidate_options'][index]
        budget=policy.portfolio;direct=round_index==0
        row={'node':node['id'],'depth':node['depth'],'stage':stage,'candidate_rank':index+1,
            'candidate':copy.deepcopy(candidate),'round':round_index,'seed':owner.seed,
            'phase':'direct' if direct else 'RRT','status':'running','work_complete':False,
            'propagated_node':None,'search':None,'replay':None,'event':None}
        report['visits'].append(row);t=clock();before=dict(ledger.total)
        emit('task_frontier_visit_start',**{k:v for k,v in row.items() if v is not None})
        phase.elapsed+=clock()-t
        try:
            with phase.active(),context(node,phase,{'kind':'task_frontier_transition','task':task,
                                                    'node':node['id'],'stage':stage,'round':round_index}):
                residual=phase.residual()
                remaining=residual['max_wall_time_s']-budget.replay_reserve_s
                available=residual['max_samples']-budget.replay_reserve_samples
                if remaining<=0:raise CycleStop('task_frontier_replay_wall_reserve:'+stage,'timeout')
                if available<=0:raise CycleStop('task_frontier_replay_check_reserve:'+stage)
                cap=budget.direct_checks if direct else budget.checks[round_index-1]
                props=0 if direct else budget.proposals[round_index-1]
                nodes=1 if direct else budget.nodes[round_index-1]
                if modern and direct:
                    cap=min(cap,max(0,policy.direct_burst_checks-service[stage]['direct_checks_since_RRT']-1))
                    if any(j[0]>0 and STAGES[report['nodes'][j[1]]['depth']]==stage for j in jobs):
                        cap=min(cap,max(0,available-1-budget.checks[0]))
                allocation=min(cap,max(0,available-int(direct)))
                direct_only=stage=='retreat_place' and node['state']['parts'][task].get('release_contact_active',False)
                key=cache.key(state=node['state'],target=candidate['joints_rad'],aux=node['backend_state'],
                    permissions={'task':task,'robot':robot,'stage':stage,'direct_only':direct_only},
                    work={'seed':owner.seed,'round':round_index,'checks':allocation,'proposals':props,
                          'expansions':nodes-1}) if cache else None
                cached=cache.get(key) if cache else None
                row['cache_hit']=cached is not None
                if cached:
                    row['cache_source_visit']=cached['source_visit'];row['reused_work']=cached['savings']
                    row['endpoint']=copy.deepcopy(cached['endpoint'])
                # A target query only rejects impossible endpoints. It never creates a node.
                if direct:
                    trial=copy.deepcopy(node['state']);trial['robots'][robot]['joints_rad']=list(candidate['joints_rad'])
                    query_phase=('PLACE_gate' if stage=='place' else
                                 'initial_retreat' if trial['robots'][robot]['stage']=='place' else 'motion')
                    endpoint_engine=child_engine(node,phase)
                    try:
                        if cached:
                            if row['endpoint']['status']!='pass':
                                row.update(status=row['endpoint']['status'],reason='endpoint_rejected',work_complete=True)
                                return
                        else:
                            endpoint=endpoint_engine.sample(trial,robot,task,query_phase,stage=='grasp')
                            row['endpoint']={'status':'pass','state':endpoint['state']}
                    except CycleStop as exc:
                        if exc.status not in ('collision','unresolved','geometry_unresolved','contact_geometry_mismatch'):raise
                        row['endpoint']={'status':exc.status,'witness':getattr(endpoint_engine,'failure',None)}
                        row.update(status=exc.status,reason='endpoint_rejected',work_complete=True)
                        if cache:cache.put(key,row,len(report['visits'])-1)
                        return
                    restore_backend(backend,node['state'],node['backend_state'])
                    if stage=='place' and getattr(policy,'refine_place_contact',False):
                        # A local IK result replaces only the proposal. No node,
                        # release or inventory change occurs before fresh replay.
                        try:
                            proposal=backend.refine_release_candidate(row['endpoint']['state'],robot,task,candidate,phase)
                        except CycleStop as exc:
                            # A failed local proposal says nothing about the remaining
                            # PLACE branches. Preserve every physical gate and let
                            # budget/global failures escape to the task boundary.
                            if exc.status not in ('contact_geometry_mismatch','ik_not_found'):
                                raise
                            row.update(status=exc.status,reason=str(exc),work_complete=True,
                                       refinement_rejected=True)
                            restore_backend(backend,node['state'],node['backend_state'])
                            return
                        if proposal is not None:
                            row['original_candidate']=copy.deepcopy(candidate)
                            candidate=proposal;row['candidate']=copy.deepcopy(proposal)
                            node['candidate_options'][index]=copy.deepcopy(proposal)
                            trial=copy.deepcopy(node['state'])
                            trial['robots'][robot]['joints_rad']=list(candidate['joints_rad'])
                            endpoint=endpoint_engine.sample(trial,robot,task,'PLACE_gate')
                            row['endpoint']={'status':'pass','state':endpoint['state']}
                            cached=None;row['cache_hit']=False
                            key=cache.key(state=node['state'],target=candidate['joints_rad'],aux=node['backend_state'],
                                permissions={'task':task,'robot':robot,'stage':stage,'direct_only':direct_only},
                                work={'seed':owner.seed,'round':round_index,'checks':allocation,'proposals':props,
                                      'expansions':nodes-1}) if cache else None
                        restore_backend(backend,node['state'],node['backend_state'])
                residual=phase.residual();remaining=residual['max_wall_time_s']-budget.replay_reserve_s
                if remaining<=0:raise CycleStop('task_frontier_replay_wall_reserve:'+stage,'timeout')
                available=residual['max_samples']-budget.replay_reserve_samples
                if available<=0:raise CycleStop('task_frontier_replay_check_reserve:'+stage)
                allocation=min(allocation,available)
                row.update(quota_checks=allocation,quota_proposals=props,quota_expansions=nodes-1)
                work=WorkVisitLedger(phase,checks=allocation,proposals=props,nodes=nodes,direct_only=direct,
                    deadline=clock()+min(remaining,budget.visit_wall_guard_s),clock=clock)
                original=backend.plan;search_t=clock();search_before=dict(ledger.total)
                try:
                    for h in (backend,getattr(backend,'resolver',None)):
                        if h is not None and hasattr(h,'ledger'):h.ledger=work
                    if cached:
                        plan=copy.deepcopy(cached['plan'])
                    elif allocation==0:
                        plan={'status':'path_search_exhausted','reason':'direct_work_reserved_for_RRT','legs':[]}
                    else:
                        plan=original(node['state'],robot,task,stage,candidate['joints_rad'],work,
                                      seed=owner.seed,direct_only=direct_only)
                except CycleStop as exc:plan={'status':exc.status,'reason':str(exc),'legs':[]}
                finally:
                    for h in (backend,getattr(backend,'resolver',None)):
                        if h is not None and hasattr(h,'ledger'):h.ledger=phase
                row['search']=plan;row['search_wall_time_s']=clock()-search_t
                row['search_cost']={k:ledger.total[k]-v for k,v in search_before.items()}
                stats=plan.get('evidence',{}).get('computation',{})
                row.update(proposals=0 if cached else stats.get('proposals',0),
                           expansions=0 if cached else max(0,stats.get('nodes',1)-1))
                if (row['search_cost']['samples']>allocation or row['proposals']>props or row['expansions']>nodes-1):
                    raise CycleStop('task_frontier_work_caps_ignored','incomplete')
                if wall_stop(plan.get('reason')) or plan['status']=='timeout':raise CycleStop(plan.get('reason'),'timeout')
                if plan['status'] not in ('pass','path_search_exhausted'):raise CycleStop(plan.get('reason'),plan['status'])
                work.guard()
                if any(str(plan.get('reason')).startswith(p) for p in ('candidate_max_','task_max_','phase_max_')):
                    raise CycleStop(plan['reason'])
                row['work_complete']=True
                if plan['status']!='pass':
                    row.update(status='path_search_exhausted',reason=plan.get('reason'))
                    if cache and not cached:cache.put(key,row,len(report['visits'])-1)
                    if round_index<len(budget.checks):jobs.append((round_index+1,node['id'],index))
                    return
                restore_backend(backend,node['state'],node['backend_state'])
                fork=child_engine(node,phase);replay_t=clock();replay_before=dict(ledger.total)
                backend.plan=lambda *a,**kw:plan
                try:
                    fork.connect(robot,task,stage,candidate['joints_rad'],direct_only=direct_only)
                    row['motion_replay_wall_time_s']=clock()-replay_t
                    row['replay']={'status':'pass','connection':fork.connections[-1]}
                    if stage in ('grasp','place'):
                        event_started=clock()
                        try:fork.event(task,robot,'grasp' if stage=='grasp' else 'release')
                        finally:row['event_wall_time_s']=clock()-event_started
                        row['event']=fork.events[-1]
                except CycleStop as exc:
                    if wall_stop(exc) or exc.status not in ('collision','unresolved','geometry_unresolved','contact_geometry_mismatch'):raise
                    row.update(status=exc.status,reason=str(exc),witness=getattr(fork,'failure',None))
                    if hasattr(backend,'report') and backend.report.get('rejected_event_state'):
                        row['rejected_event_state']=copy.deepcopy(backend.report['rejected_event_state'])
                    return
                finally:
                    backend.plan=original
                    row['replay_wall_time_s']=clock()-replay_t
                    row['replay_cost']={k:ledger.total[k]-v for k,v in replay_before.items()}
                phase.guard()
                if len(report['nodes'])>=policy.max_states:raise CycleStop('task_frontier_max_states')
                next_node={'id':len(report['nodes']),'parent':node['id'],'depth':node['depth']+1,
                    'state':copy.deepcopy(fork.state),'backend_state':backend_state(backend),
                    'path':node['path']+[{'connection':fork.connections[-1],
                                         'events':list(fork.events)}],
                    'candidate_options':None,'via':len(report['visits'])-1}
                report['nodes'].append(next_node)
                row.update(status='pass',reason='search_replay_event_verified',propagated_node=next_node['id'])
                if cache and not cached:cache.put(key,row,len(report['visits'])-1)
        finally:
            row['cost']={k:ledger.total[k]-v for k,v in before.items()};row['wall_time_s']=clock()-t
            if modern:
                svc=service[stage]
                if direct:
                    svc['direct_visits_since_RRT']+=1
                    svc['direct_checks_since_RRT']+=(row.get('search_cost') or {}).get('samples',0)+int(row.get('endpoint') is not None and not row.get('cache_hit'))
                else:
                    svc['direct_visits_since_RRT']=0;svc['direct_checks_since_RRT']=0
                    svc['RRT_visits']+=1;svc['RRT_checks']+=(row.get('search_cost') or {}).get('samples',0)
                    svc['RRT_proposals']+=row.get('proposals',0);svc['RRT_expansions']+=row.get('expansions',0)
            log_started=clock()
            emit('task_frontier_visit_done',**{k:v for k,v in row.items() if k in
                 ('node','stage','candidate_rank','round','status','reason','work_complete','cost','wall_time_s','propagated_node')})
            phase.elapsed+=clock()-log_started
            phase.guard()
    try:
        prepare(node)
        while jobs:
            # Direct work descends verified prefixes; RRT revisits older alternatives
            # before deepening a blocked downstream branch. No wall-based ranking.
            forced=[]
            if modern:
                for job in jobs:
                    if job[0]==0:continue
                    stage=STAGES[report['nodes'][job[1]]['depth']];svc=service[stage]
                    scarce=phases[stage].residual()['max_samples']-policy.portfolio.replay_reserve_samples<=policy.portfolio.checks[0]
                    if (svc['direct_visits_since_RRT']>=policy.direct_burst_visits
                        or svc['direct_checks_since_RRT']>=policy.direct_burst_checks or scarce):forced.append(job)
            if forced:
                selected=min(forced);jobs.remove(selected)
                emit('task_frontier_RRT_reserved_dispatch',node=selected[1],round=selected[0],candidate_rank=selected[2]+1)
            else:
                jobs.sort(key=lambda j:(j[0],-report['nodes'][j[1]]['depth'] if j[0]==0 else j[1],j[1],j[2]))
                selected=jobs.pop(0)
            round_index,node_id,index=selected;node=report['nodes'][node_id]
            visit(node,index,round_index)
            child_id=report['visits'][-1]['propagated_node']
            if child_id is None:continue
            child=report['nodes'][child_id]
            if child['depth']==len(STAGES):
                owner.state=copy.deepcopy(child['state'])
                owner.connections.extend(p['connection'] for p in child['path'])
                owner.events.extend(event for p in child['path'] for event in p['events'])
                restore_backend(backend,owner.state,child['backend_state'])
                owner.commit_task(task,robot)
                ids=[];cursor=child
                while cursor['parent'] is not None:
                    ids.append(cursor['id']);cursor=report['nodes'][cursor['parent']]
                report.update(status='pass',completion='complete',reason='task_release_retreat_and_commit_verified',
                              selected_node_ids=list(reversed(ids)))
                return
            prepare(child)
        report.update(status='path_search_exhausted',completion='complete',reason='task_frontier_work_rounds_exhausted',
                      deterministic_work_exhausted=True)
        raise CycleStop(report['reason'])
    except CycleStop as exc:
        timeout=exc.status=='timeout' or wall_stop(exc)
        if report['status']!='path_search_exhausted':
            report.update(status='timeout' if timeout else exc.status,completion='incomplete',reason=str(exc))
        if report['visits'] and report['visits'][-1]['status']=='running':
            report['visits'][-1].update(status=report['status'],reason=str(exc))
        raise CycleStop(str(exc),report['status'])
    finally:
        report.update(wall_time_s=clock()-begun,cost={k:ledger.total[k]-v for k,v in cost0.items()},
                      phase_costs={s:p.report_phase() for s,p in phases.items()},pending_jobs=len(jobs))
        restore_backend(backend,owner.state,backend_state(backend) if report['status']=='pass' else initial_aux)
