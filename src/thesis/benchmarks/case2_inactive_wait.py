"""Opt-in joint inactive parking / complete active-task frontier, method agnostic.

All paths originate in the live task boundary. No proposal/layout provenance or
archived trajectory is an input. Speculation is never a persistent robot reset.
"""
import copy
import math
from contextlib import contextmanager
from dataclasses import dataclass,replace
from unittest.mock import patch
from thesis.benchmarks.case2_cycle_policy import TaskFrontierPolicy,PortfolioCycleEngine
from thesis.benchmarks.case2_cycle_v2 import CycleEngine,CycleStop,STAGES
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks.case2_task_frontier import PhaseLedger,backend_state,restore_backend
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_work_portfolio import WorkPortfolioBudget,wall_stop

VERSION='case2_inactive_wait_v1'

@dataclass(frozen=True)
class InactiveWaitPolicy(TaskFrontierPolicy):
    intermediate_count:int=3
    round_weights:tuple=(.25,.75)
    generation_checks:int=512
    generation_wall_s:float=20.
    waiting_policy_version:str=VERSION

    def __post_init__(self):
        super().__post_init__()
        if (self.waiting_policy_version!=VERSION or type(self.intermediate_count) is not int
            or not 0<=self.intermediate_count<=5 or self.round_weights!=(.25,.75)
            or type(self.generation_checks) is not int or self.generation_checks<2
            or not math.isfinite(self.generation_wall_s) or self.generation_wall_s<=0):
            raise ValueError('unsupported inactive-wait policy')

    def descriptor(self):
        return {**super().descriptor(),'inactive_wait':{'version':VERSION,
            'intermediate_count':self.intermediate_count,'round_weights':list(self.round_weights),
            'generation_checks':self.generation_checks,'generation_wall_s':self.generation_wall_s,
            'pose_source':'live boundary; fresh verified parking to configured HOME; actual path samples by joint arc',
            'selection':'first complete parking+task in deterministic round/pose order',
            'commit':'only full release+retreat chain; speculative failures leave boundary unchanged',
            'quotas':'fixed per-option task shares and per-phase shares; global 120/600/1800 caps never reset'}}

    @classmethod
    def from_descriptor(cls,value):
        w=value['inactive_wait']
        kwargs={k:value[k] for k in ('version','max_states','direct_burst_visits','direct_burst_checks')}
        kwargs['refine_place_contact']='PLACE_refinement' in value
        result=cls(edge=MotionBudget(**value['edge']),portfolio=WorkPortfolioBudget(**{
            k:tuple(v) if k in ('checks','nodes','proposals') else v for k,v in value['portfolio'].items()}),
            intermediate_count=w['intermediate_count'],round_weights=tuple(w['round_weights']),
            generation_checks=w['generation_checks'],generation_wall_s=w['generation_wall_s'],**kwargs)
        if fingerprint(result.descriptor())!=fingerprint(value):raise ValueError('waiting policy descriptor mismatch')
        return result

class SliceLedger:
    """Fixed work slice of ONE shared parent task. Child begin() cannot reset it."""
    def __init__(self,parent,caps,label):
        self.parent,self.caps,self.label=parent,caps,label
        self.before=dict(parent.total);self.started=parent.clock()
    def __getattr__(self,k):return getattr(self.parent,k)
    def begin(self,name):self.guard()
    def begin_edge(self,name):self.guard()
    def close_edge(self):pass
    def guard(self):
        self.parent.guard()
        if self.clock()-self.started>=self.caps['max_wall_time_s']:
            raise CycleStop('waiting_option_wall_guard:'+self.label,'timeout')
    def charge(self,k):
        self.guard()
        if self.total[k]-self.before[k]>=self.caps['max_'+k]:
            raise CycleStop('waiting_option_work_quota:'+k,'path_search_exhausted')
        self.parent.charge(k)
    def residual(self):
        self.guard();r=self.parent.residual()
        r['max_wall_time_s']=min(r['max_wall_time_s'],self.caps['max_wall_time_s']-(self.clock()-self.started))
        for k in self.total:r['max_'+k]=min(r['max_'+k],self.caps['max_'+k]-self.total[k]+self.before[k])
        return r

class SharedPhase(PhaseLedger):
    def __init__(self,parent,budget,stage,shared,global_budget):
        super().__init__(parent,budget,stage)
        self.shared=shared.setdefault(stage,{'used':dict.fromkeys(parent.total,0),'elapsed':0.})
        self.global_budget=global_budget
    @contextmanager
    def active(self):
        t=self.clock()
        try:
            with super().active():yield self
        finally:self.shared['elapsed']+=self.clock()-t
    def global_wall(self):
        return self.shared['elapsed']+(self.clock()-self.started if self.started is not None else 0.)
    def guard(self):
        super().guard()
        if self.global_wall()>=self.global_budget.max_wall_time_s:
            raise CycleStop('waiting_shared_phase_wall:'+self.stage,'timeout')
    def charge(self,k):
        self.guard()
        if self.shared['used'][k]>=getattr(self.global_budget,'max_'+k):
            raise CycleStop('waiting_shared_phase_work:'+self.stage+':'+k)
        super().charge(k);self.shared['used'][k]+=1
    def residual(self):
        r=super().residual()
        r['max_wall_time_s']=min(r['max_wall_time_s'],self.global_budget.max_wall_time_s-self.global_wall())
        for k in self.total:r['max_'+k]=min(r['max_'+k],getattr(self.global_budget,'max_'+k)-self.shared['used'][k])
        return r

@contextmanager
def bound_backend(backend,ledger):
    holders=[h for h in (backend,getattr(backend,'resolver',None)) if h is not None and hasattr(h,'ledger')]
    previous=[(h,h.ledger) for h in holders]
    for h in holders:h.ledger=ledger
    try:yield
    finally:
        for h,v in previous:h.ledger=v

def path_options(state,robot,connection,count):
    legs=[[list(q['state']['robots'][robot]['joints_rad']) for q in leg['samples']] for leg in connection['replay']]
    samples=[];arc=0.;previous=None
    for li,leg in enumerate(legs):
        for si,q in enumerate(leg):
            if previous is not None:arc+=math.dist(previous,q)
            samples.append((arc,li,si,q));previous=q
    current=state['robots'][robot]['joints_rad'];seen={tuple(current)}
    options=[{'id':'current','joints_rad':list(current),'legs':[]}]
    if not samples or arc==0:return options
    for name,fraction in [('HOME',1.)]+[(f'intermediate_{i}',i/(count+1)) for i in range(1,count+1)]:
        at,li,si,q=min(samples,key=lambda s:(abs(s[0]-fraction*arc),s[1],s[2]))
        if tuple(q) in seen:continue
        prefix=copy.deepcopy(legs[:li])+[copy.deepcopy(legs[li][:si+1])]
        prefix=[leg for leg in prefix if len(leg)>1]
        if not prefix:continue
        seen.add(tuple(q));options.append({'id':name,'joints_rad':list(q),'legs':prefix,
            'requested_progress':fraction,'actual_progress':at/arc,'path_sample':[li,si]})
    return options

def replay_option(child,option,passive,stage):
    """Fresh checks and timed replay of this invocation's new parking path."""
    if not option['legs']:return
    before=copy.deepcopy(child.state);backend=child.backend;original=backend.plan
    def verified(state,robot,task,to,target,ledger,**kw):
        if robot!=passive or task is not None or state!=before or target!=option['joints_rad']:
            raise CycleStop('waiting_prefix_discontinuity','incomplete')
        legs=[]
        for qs in option['legs']:
            ledger.charge('segments');samples=[]
            for i,q in enumerate(qs):
                trial=copy.deepcopy(before);trial['robots'][passive]['joints_rad']=list(q)
                row=child.sample(trial,passive,None,'motion')
                samples.append({'joints_rad':list(q),'alpha':i/(len(qs)-1),'collision_free':row['status']=='pass'})
            legs.append({'segment_ok':True,'samples':samples})
        backend.apply(copy.deepcopy(before))
        return {'status':'pass','reason':'fresh_invocation_parking_prefix_rechecked','legs':legs}
    backend.plan=verified
    try:CycleEngine.connect(child,passive,None,stage,option['joints_rad'])
    finally:backend.plan=original


def run_wait_task(owner,task,robot,*,task_engine=PortfolioCycleEngine):
    policy=owner.policy;root=owner.ledger;backend=owner.backend
    boundary=copy.deepcopy(owner.state);aux=backend_state(backend)
    passive=next(r for r in boundary['robots'] if r!=robot)
    if any(a['holding'] is not None or a['tool_closed'] for a in boundary['robots'].values()):
        raise CycleStop('waiting_policy_requires_released_task_boundary','incomplete')
    root.begin(task);root.close_edge();shared={};started=root.report()
    audit={'schema':VERSION,'task':task,'active_robot':robot,'passive_robot':passive,
        'boundary':copy.deepcopy(boundary),'options':[],'attempts':[],'selected':None,
        'status':'search_inconclusive','shared_phases':shared,'policy':policy.descriptor()}
    owner.portfolios.append({'task':task,'robot':robot,'stage':'inactive_wait','search':audit})
    inner=TaskFrontierPolicy(edge=policy.edge,portfolio=policy.portfolio,refine_place_contact=policy.refine_place_contact,
        max_states=policy.max_states,direct_burst_visits=policy.direct_burst_visits,direct_burst_checks=policy.direct_burst_checks)
    options=[{'id':'current','joints_rad':list(boundary['robots'][passive]['joints_rad']),'legs':[]}]
    queries=backend.report.setdefault('queries',[])
    def first_witness(start):
        return next((copy.deepcopy(q) for q in queries[start:] if q.get('snapshot',{}).get('collisions',{}).get('unexpected')),None)
    try:
        gen_before=root.report();q0=len(queries)
        caps=root.residual();caps['max_samples']=min(caps['max_samples'],policy.generation_checks)
        caps['max_wall_time_s']=min(caps['max_wall_time_s'],policy.generation_wall_s)
        view=SliceLedger(root,caps,'generation')
        phase=SharedPhase(view,policy.edge,'inactive_parking',shared,policy.edge)
        generated=CycleEngine(backend,boundary,phase,owner.profile,owner.seed)
        try:
            with phase.active(),bound_backend(backend,phase):
                CycleEngine.connect(generated,passive,None,'inactive_wait_generate_HOME',backend.homes[passive])
            options=path_options(boundary,passive,generated.connections[-1],policy.intermediate_count)
            audit['generation']={'status':'pass','connection':generated.connections[-1]}
        except CycleStop as exc:
            audit['generation']={'status':'search_inconclusive','reason':str(exc),
                'connections':generated.connections,'first_witness':first_witness(q0)}
            if exc.status in ('execution_interrupted','incomplete'):raise
        finally:
            audit['generation']['cost']={k:root.report()[k]-v for k,v in gen_before.items()}
            restore_backend(backend,boundary,aux)
        audit['options']=copy.deepcopy(options)
        available=root.residual();n=len(options)
        for round_index,weight in enumerate(policy.round_weights):
            for index,option in enumerate(options):
                root.guard();restore_backend(backend,boundary,aux)
                caps={k:(v*weight/n if k=='max_wall_time_s' else max(1,int(v*weight/n))) for k,v in available.items()}
                view=SliceLedger(root,caps,f'{round_index}/{index}')
                # Each phase also has a fixed share; aggregate original phase caps
                # remain shared across ALL poses/restarts, including replays/events.
                local_edge=replace(policy.edge,max_wall_time_s=policy.edge.max_wall_time_s*weight/n,
                    max_samples=max(2,int(policy.edge.max_samples*weight/n)),
                    max_segments=max(1,int(policy.edge.max_segments*weight/n)))
                reserve=replace(policy.portfolio,
                    replay_reserve_s=min(policy.portfolio.replay_reserve_s,local_edge.max_wall_time_s*.15),
                    replay_reserve_samples=min(policy.portfolio.replay_reserve_samples,max(1,local_edge.max_samples//4)))
                task_policy=replace(inner,portfolio=reserve)
                child=task_engine(backend,boundary,view,owner.profile,owner.seed,policy=task_policy)
                child.phase_factory=lambda parent,budget,stage:SharedPhase(parent,local_edge,stage,shared,policy.edge)
                entry={'round':round_index,'option':index,'pose_id':option['id'],'quota':caps,
                    'phase_quota':vars(local_edge),'status':'running','committed':False}
                audit['attempts'].append(entry);before=root.report();q0=len(queries)
                try:
                    parking=SharedPhase(view,local_edge,'inactive_parking',shared,policy.edge)
                    with parking.active(),bound_backend(backend,parking):
                        original_ledger=child.ledger;child.ledger=parking
                        try:replay_option(child,option,passive,'inactive_wait:'+task+':'+option['id'])
                        finally:child.ledger=original_ledger
                    parked=copy.deepcopy(child.state);entry['parking_state']=parked
                    entry['parking_duration_s']=parked['time_s']-boundary['time_s']
                    with bound_backend(backend,view):child.task(task,{'robot':robot})
                    # Native frontier supplies the only commit after exact release
                    # and retreat. Reject a backend/engine violating this contract.
                    if ([c['to'] for c in child.connections if c.get('task')==task and c.get('status')=='pass']!=list(STAGES)
                        or [e['event'] for e in child.events if e.get('task')==task and e.get('status')=='pass']!=['grasp','release']
                        or any(child.state['parts'][pid]!=v for pid,v in boundary['parts'].items() if pid!=task)
                        or len(child.commits)!=1 or child.commits[0]['task']!=task
                        or child.state['robots'][passive]!=parked['robots'][passive]
                        or child.state['inventory']!={**boundary['inventory'],task:'installed_goal'}
                        or child.state['parts'][task]['world_transform']!=backend.goals[task]):
                        raise CycleStop('waiting_complete_chain_contract','incomplete')
                    owner.state=copy.deepcopy(child.state)
                    owner.connections.extend(child.connections);owner.events.extend(child.events)
                    owner.commits.extend(child.commits);owner.timeline.extend(child.timeline)
                    entry.update(status='pass',committed=True)
                    audit.update(status='pass',selected={'round':round_index,'option':index,'pose_id':option['id'],
                        'parking_duration_s':entry['parking_duration_s'],'parking_state':parked})
                    return
                except CycleStop as exc:
                    entry.update(status='search_inconclusive',stop_status=exc.status,reason=str(exc))
                    if exc.status in ('execution_interrupted','incomplete'):
                        entry['status']=exc.status
                        raise
                except Exception as exc:
                    entry.update(status='infrastructure_error',error={'type':type(exc).__name__,'message':str(exc)})
                    audit['status']='infrastructure_error'
                    raise
                finally:
                    entry.update(cost={k:root.report()[k]-v for k,v in before.items()},
                        first_witness=first_witness(q0),frontiers=child.portfolios,
                        query_range=[q0,len(queries)])
                    if not entry['committed']:restore_backend(backend,boundary,aux)
        raise CycleStop('inactive_wait_options_inconclusive','timeout' if any(wall_stop(e.get('reason','')) for e in audit['attempts']) else 'path_search_exhausted')
    finally:
        audit['cost']={k:root.report()[k]-v for k,v in started.items()}
        if audit['selected'] is None:
            owner.state=copy.deepcopy(boundary);restore_backend(backend,boundary,aux)
