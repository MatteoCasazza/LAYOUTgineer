"""Work-bounded portfolio v2. Wall time is a watchdog, never a ranking quota."""
import copy
from dataclasses import asdict, dataclass
import math
import time

from thesis.benchmarks.case2_branch_portfolio import progress_score
from thesis.benchmarks.case2_cycle_v2 import CycleStop

VERSION='case2_branch_work_portfolio_v2'


def wall_stop(reason):
    reason=str(reason).lower()
    return 'wall_time' in reason or 'wall_guard' in reason or 'timeout' in reason


@dataclass(frozen=True)
class WorkPortfolioBudget:
    direct_checks: int = 128
    proposals: tuple = (8, 32, 128)
    nodes: tuple = (16, 64, 64)  # Includes start; successful expansions <= nodes-1.
    checks: tuple = (768, 1536, 3072)
    visit_wall_guard_s: float = 120.
    replay_reserve_s: float = 18.
    replay_reserve_samples: int = 600

    def __post_init__(self):
        if (type(self.direct_checks) is not int or self.direct_checks<=0
            or not self.proposals or not len(self.proposals)==len(self.nodes)==len(self.checks)
            or any(type(v) is not int or v<=0 for seq in (self.proposals,self.nodes,self.checks) for v in seq)
            or type(self.replay_reserve_samples) is not int or self.replay_reserve_samples<0
            or type(self.visit_wall_guard_s) not in (int,float)
            or not math.isfinite(self.visit_wall_guard_s) or self.visit_wall_guard_s<=0
            or type(self.replay_reserve_s) not in (int,float)
            or not math.isfinite(self.replay_reserve_s) or self.replay_reserve_s<0):
            raise ValueError('Positive work caps and finite watchdog/reserves required')


class WorkVisitLedger:
    def __init__(self,parent,*,checks,proposals,nodes,direct_only,deadline,clock):
        self.parent,self.clock,self.deadline=parent,clock,deadline
        self.before=parent.total['samples'];self.checks=checks
        self.detour_max_proposals=proposals
        self.detour_max_nodes=nodes
        self.detour_direct_only=direct_only

    def __getattr__(self,name):return getattr(self.parent,name)

    def guard(self):
        self.parent.guard()
        if self.clock()>=self.deadline:raise CycleStop('portfolio_wall_guard','timeout')

    def charge(self,name):
        self.guard()
        if name=='samples' and self.parent.total[name]-self.before>=self.checks:
            raise CycleStop('visit_max_collision_checks')
        self.parent.charge(name)

    def residual(self):
        self.guard();row=self.parent.residual()
        row['max_wall_time_s']=min(row['max_wall_time_s'],self.deadline-self.clock())
        row['max_samples']=min(row['max_samples'],self.checks-self.parent.total['samples']+self.before)
        return row


def search_work_branches(candidates,start,attempt,ledger,*,seed=7,budget=None,
                         clock=time.perf_counter,progress=None,report_sink=None):
    """All direct visits first; select earliest passing IK rank, then seeded RRT.

    Restarts repeat and charge direct checks. No archived paths or paused trees.
    An early collision/pass or an attained work cap completes a visit; wall cuts
    abort the portfolio as timeout/incomplete without ranking the partial visit.
    """
    budget=budget or WorkPortfolioBudget();begun=clock()
    report={'schema':VERSION,'seed':seed,'budget':asdict(budget),'branches':copy.deepcopy(candidates),
        'visits':[],'status':'path_search_exhausted','reason':'work_rounds_exhausted',
        'completion':'complete','deterministic_work_exhausted':False,
        'selected_branch_rank':None,'selected_plan':None,'persisted_in_edge_resume':False,
        'restart_semantics':'same_seed_restart; repeated direct and RRT checks charged'}
    if report_sink:report_sink(report)
    scores={i:1. for i in range(len(candidates))};direct_winners=[]

    def visit(rank,round_index,checks,proposals,nodes,direct):
        residual=ledger.residual()
        wall=residual['max_wall_time_s']-budget.replay_reserve_s
        available=residual['max_samples']-budget.replay_reserve_samples
        if wall<=0:raise CycleStop('search_wall_reserve_before_work_complete','timeout')
        if available<=0:raise CycleStop('search_collision_check_reserve_reached')
        allocation=min(checks,available)
        candidate=candidates[rank]
        row={'branch_rank':rank+1,'branch_id':candidate['id'],'IK_seed':candidate.get('seed'),
            'search_seed':seed,'round':round_index,'phase':'direct' if direct else 'RRT',
            'quota_checks':allocation,'requested_checks':checks,
            'quota_proposals':proposals,'quota_nodes':nodes,
            'work_complete':False,'ranking_eligible':False,'completion':'incomplete'}
        report['visits'].append(row)
        # The absolute watchdog includes logging; logging never changes work caps.
        deadline=clock()+min(wall,budget.visit_wall_guard_s)
        if progress:progress('branch_visit_start',**row)
        before=copy.deepcopy(ledger.total);started=clock()
        view=WorkVisitLedger(ledger,checks=allocation,proposals=proposals,nodes=nodes,
                             direct_only=direct,deadline=deadline,clock=clock)
        stop=None
        try:
            view.guard();plan=attempt(candidate,view,seed)
        except CycleStop as exc:
            stop=exc;plan={'status':exc.status,'reason':str(exc),'legs':[]}
        stats=plan.get('evidence',{}).get('computation',{})
        row.update(plan=plan,status=plan['status'],reason=plan.get('reason'),wall_time_s=clock()-started,
            cost={k:ledger.total[k]-v for k,v in before.items()},
            proposals=stats.get('proposals',0),expansions=max(0,stats.get('nodes',1)-1))
        if row['cost']['samples']>allocation or row['proposals']>proposals or row['expansions']>nodes-1:
            raise CycleStop('planner_ignored_visit_work_caps','incomplete')
        if wall_stop(row['reason']) or plan['status']=='timeout':
            raise CycleStop(row['reason'],'timeout')
        if stop is not None and stop.status!='path_search_exhausted':raise stop
        if any(str(row['reason']).startswith(prefix) for prefix in ('candidate_max_','task_max_','edge_max_')):
            raise CycleStop(row['reason'])
        if plan['status'] not in ('pass','path_search_exhausted'):
            raise CycleStop(plan.get('reason','planner_incomplete'),plan['status'])
        # Detect an in-flight operation which returned after the watchdog.
        view.guard()
        row.update(work_complete=True,ranking_eligible=True,completion='complete')
        scores[rank]=min(scores[rank],progress_score(plan,start,candidate['joints_rad']))
        row['progress_score']=scores[rank]
        if progress:progress('branch_visit_done',**{k:v for k,v in row.items() if k!='plan'})
        ledger.guard()
        return plan

    def select(rank,plan):
        report.update(status='pass',reason='work_bounded_path_found',selected_branch_rank=rank+1,
                      selected_plan=plan,completion='complete')

    try:
        for rank in range(len(candidates)):
            plan=visit(rank,0,budget.direct_checks,0,1,True)
            if plan['status']=='pass':direct_winners.append((rank,plan))
        if direct_winners:
            select(*direct_winners[0]);return report
        for round_index,limits in enumerate(zip(budget.checks,budget.proposals,budget.nodes),1):
            order=sorted(range(len(candidates)),key=lambda i:(scores[i],i))
            for rank in order:
                plan=visit(rank,round_index,*limits,False)
                if plan['status']=='pass':select(rank,plan);return report
        report['deterministic_work_exhausted']=True
    except CycleStop as exc:
        if exc.status=='timeout' or wall_stop(exc):
            report.update(status='timeout',reason=str(exc),completion='incomplete',
                          deterministic_work_exhausted=False)
            if report['visits'] and not report['visits'][-1]['work_complete']:
                report['visits'][-1].update(status='timeout',reason=str(exc),completion='incomplete')
        elif exc.status=='path_search_exhausted':
            report.update(reason=str(exc),deterministic_work_exhausted=True)
        else:
            report.update(status=exc.status,reason=str(exc),completion='incomplete')
            raise
    finally:
        report['wall_time_s']=clock()-begun
        report['branches_tried']=len({v['branch_rank'] for v in report['visits']})
        report['visit_count']=len(report['visits'])
        report['computation']={'collision_checks':sum(v.get('cost',{}).get('samples',0) for v in report['visits']),
            'proposals':sum(v.get('proposals',0) for v in report['visits']),
            'expansions':sum(v.get('expansions',0) for v in report['visits'])}
    return report
