"""Deterministic two-edge lookahead. Callbacks always operate on speculative state."""
import copy
from dataclasses import asdict
import time

from thesis.benchmarks.case2_branch_portfolio import progress_score
from thesis.benchmarks.case2_cycle_v2 import CycleStop
from thesis.benchmarks.case2_work_portfolio import WorkVisitLedger, wall_stop

VERSION = 'case2_grasp_frontier_v1'


def search_grasp_frontier(parents, start, outgoing, attempt, ledger, *, budget, seed=7,
                          clock=time.perf_counter, progress=None, report_sink=None):
    """One direct continuation per parent, then bounded, interleaved work rounds.

    Parent order is fresh IK order. After screening, complete outgoing paths rank
    before missing outgoing paths, followed by incoming checked-prefix score/ID.
    No measured time or archived state enters scheduling. Retrying repeats and
    charges seeded work; this version does not resume inside the frontier.
    """
    begun=clock();initial_cost=dict(ledger.total)
    report={'schema':VERSION,'seed':seed,'budget':asdict(budget),'parents':[], 'visits':[],
        'status':'incomplete','search_status':'incomplete','completion':'incomplete',
        'reason':None,'selected_parent_rank':None,'selected_plans':None,
        'deterministic_work_exhausted':False,'replay':[],
        'schedule':'screen incoming direct + first outgoing direct per parent; then frozen '
                   '(outgoing_missing, incoming_prefix_score, parent_rank) per round',
        'resume':'incomplete task restarts from task boundary; no in-frontier resume'}
    if report_sink:report_sink(report)
    def emit(kind,**kw):
        if progress:progress(kind,**kw)
    def guard_search():
        residual=ledger.residual()
        if residual['max_wall_time_s']<=budget.replay_reserve_s:
            raise CycleStop('frontier_replay_wall_reserve','timeout')
        if residual['max_samples']<=budget.replay_reserve_samples:
            raise CycleStop('frontier_replay_check_reserve')
        return residual
    def visit(parent,stage,candidate,round_index):
        residual=guard_search(); direct=round_index==0
        checks=budget.direct_checks if direct else budget.checks[round_index-1]
        proposals=0 if direct else budget.proposals[round_index-1]
        nodes=1 if direct else budget.nodes[round_index-1]
        row={'parent_rank':parent['rank'],'parent_IK_id':parent['candidate']['id'],
            'stage':stage,'candidate':copy.deepcopy(candidate),'round':round_index,
            'phase':'direct' if direct else 'RRT','seed':seed,
            'quota_checks':min(checks,residual['max_samples']-budget.replay_reserve_samples),
            'quota_proposals':proposals,'quota_expansions':nodes-1,
            'work_complete':False,'ranking_eligible':False}
        report['visits'].append(row)
        deadline=clock()+min(budget.visit_wall_guard_s,residual['max_wall_time_s']-budget.replay_reserve_s)
        view=WorkVisitLedger(ledger,checks=row['quota_checks'],proposals=proposals,nodes=nodes,
                             direct_only=direct,deadline=deadline,clock=clock)
        before=dict(ledger.total);t=clock()
        emit('frontier_visit_start',**row)
        try:
            view.guard()
            plan=attempt(parent['candidate'],stage,candidate,view,seed)
        except CycleStop as exc:
            plan={'status':exc.status,'reason':str(exc),'legs':[]}
        finally:
            row.update(cost={k:ledger.total[k]-v for k,v in before.items()},wall_time_s=clock()-t)
        row.update(plan=plan,status=plan['status'],reason=plan.get('reason'))
        stats=plan.get('evidence',{}).get('computation',{})
        row.update(proposals=stats.get('proposals',0),expansions=max(0,stats.get('nodes',1)-1))
        if (row['cost']['samples']>row['quota_checks'] or row['proposals']>proposals
                or row['expansions']>nodes-1):
            raise CycleStop('frontier_planner_ignored_work_caps','incomplete')
        if wall_stop(row['reason']) or row['status']=='timeout':
            raise CycleStop(row['reason'],'timeout')
        if row['status'] not in ('pass','path_search_exhausted'):
            raise CycleStop(row['reason'],row['status'])
        if any(str(row['reason']).startswith(p) for p in ('candidate_max_','task_max_','edge_max_')):
            raise CycleStop(row['reason'])
        view.guard()
        row.update(work_complete=True,ranking_eligible=True)
        if stage=='pre_grasp':
            parent['incoming_score']=min(parent['incoming_score'],progress_score(plan,start,candidate['joints_rad']))
        if plan['status']=='pass':
            parent['incoming' if stage=='pre_grasp' else 'outgoing']=plan
            if stage=='grasp':parent['selected_grasp']=copy.deepcopy(candidate)
        emit('frontier_visit_done',**{k:v for k,v in row.items() if k!='plan'})
        return plan
    def select(parent):
        if parent['incoming'] is None or parent['outgoing'] is None:return False
        report.update(status='pending_replay',search_status='pass',reason='two_edges_found_pending_replay',
            selected_parent_rank=parent['rank'],
            selected_plans=[parent['incoming'],parent['outgoing']])
        return True
    try:
        for rank,candidate in enumerate(parents,1):
            parent={'rank':rank,'candidate':copy.deepcopy(candidate),'incoming':None,'outgoing':None,
                    'incoming_score':1.,'grasp_candidates':[],'direct_outgoing_visited':0}
            report['parents'].append(parent)
            visit(parent,'pre_grasp',candidate,0)
            guard_search()
            before=dict(ledger.total);t=clock()
            parent['grasp_candidates']=copy.deepcopy(outgoing(candidate))
            parent['IK_cost']={k:ledger.total[k]-v for k,v in before.items()}
            parent['IK_wall_time_s']=clock()-t
            guard_search()
            if parent['grasp_candidates']:
                visit(parent,'grasp',parent['grasp_candidates'][0],0)
                parent['direct_outgoing_visited']=1
            if select(parent):return report
        for round_index in range(1,len(budget.checks)+1):
            order=sorted(report['parents'],key=lambda p:(p['outgoing'] is None,p['incoming_score'],p['rank']))
            for parent in order:
                if parent['incoming'] is None:visit(parent,'pre_grasp',parent['candidate'],round_index)
                if select(parent):return report
                candidates=parent['grasp_candidates'];i=parent['direct_outgoing_visited']
                if parent['outgoing'] is None and i<len(candidates):
                    visit(parent,'grasp',candidates[i],0);parent['direct_outgoing_visited']+=1
                if select(parent):return report
                if parent['outgoing'] is None and candidates:
                    visit(parent,'grasp',candidates[(round_index-1)%len(candidates)],round_index)
                if select(parent):return report
        report.update(status='path_search_exhausted',search_status='path_search_exhausted',
            reason='frontier_work_rounds_exhausted',completion='complete',deterministic_work_exhausted=True)
    except CycleStop as exc:
        timeout=exc.status=='timeout' or wall_stop(exc)
        report.update(status='timeout' if timeout else exc.status,search_status='timeout' if timeout else exc.status,
                      reason=str(exc),completion='incomplete',deterministic_work_exhausted=False)
        if report['visits'] and not report['visits'][-1]['work_complete']:
            report['visits'][-1].update(status=report['status'],reason=str(exc))
    finally:
        report['search_wall_time_s']=clock()-begun
        report['visit_cost']={k:sum(v['cost'][k] for v in report['visits']) for k in ledger.total}
        report['search_cost']={k:ledger.total[k]-v for k,v in initial_cost.items()}
        report['proposals']=sum(v.get('proposals',0) for v in report['visits'])
        report['expansions']=sum(v.get('expansions',0) for v in report['visits'])
        report['unvisited_grasp_alternatives']=sum(len(p['grasp_candidates'])-p['direct_outgoing_visited']
                                                  for p in report['parents'])
    return report
