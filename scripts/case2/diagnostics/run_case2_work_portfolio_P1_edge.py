"""Exactly one fresh DIRECT HOME->pre-grasp P1 run with WorkPortfolioPolicy v2."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys
import time
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src'))
sys.path.insert(0,str(Path(__file__).resolve().parent))
import run_case2_general_portfolio_p1 as general
from run_case2_nominal_cold_start import atomic_json
from thesis.benchmarks.case2_cycle_policy import WorkPortfolioPolicy
from thesis.benchmarks.case2_cycle_v2 import CycleEngine


def branch_records(result):
    searches=result.get('branch_portfolios',[])
    if not searches:return []
    report=searches[0]['search'];records=[]
    for rank,candidate in enumerate(report['branches'],1):
        visits=[v for v in report['visits'] if v['branch_rank']==rank]
        directs=[v for v in visits if v['phase']=='direct']
        direct=directs[0] if directs else None
        evidence=direct.get('plan',{}).get('evidence',{}) if direct else {}
        attempts=evidence.get('attempted_edges',[])
        samples=attempts[0].get('samples',[]) if attempts else []
        raw_direct=evidence.get('direct')
        records.append({'rank':rank,'IK_id':candidate['id'],'IK_seed':candidate.get('seed'),
            'joints_rad':candidate['joints_rad'],'FK_residual':candidate.get('FK_residual'),
            'direct':{'status':'not_run' if direct is None else direct['status'],
                'work_complete':False if direct is None else direct['work_complete'],
                'segment_resolved':raw_direct is not None,
                'segment_pass':raw_direct.get('segment_ok') if raw_direct is not None else None,
                'quota_checks':direct['quota_checks'] if direct else None,
                'charged_checks':direct.get('cost',{}).get('samples',0) if direct else 0,
                'returned_samples':len(samples),'reason':direct.get('reason') if direct else 'not_visited',
                'wall_s':direct.get('wall_time_s') if direct else 0.,
                'first_witness':evidence.get('first_collision_witness'),
                'last_checked_sample':evidence.get('last_checked_sample')},
            'RRT_visits':[{k:copy.deepcopy(v.get(k)) for k in ('round','quota_checks','requested_checks',
                'quota_proposals','quota_nodes','cost','proposals','expansions','status','reason',
                'wall_time_s','work_complete','ranking_eligible','progress_score')} for v in visits if v['phase']=='RRT']})
    return records


def run(directory):
    replay={};original=CycleEngine.connect
    def timed(engine,*a,**kw):
        before=dict(engine.ledger.total);started=time.perf_counter()
        try:return original(engine,*a,**kw)
        finally:
            replay.update(wall_s=time.perf_counter()-started,
                          checks=engine.ledger.total['samples']-before['samples'])
    # Only policy selection and timing instrumentation differ from the tested
    # general edge runner; no endpoint, model or collision callback is replaced.
    with patch.object(general,'BranchPortfolioPolicy',WorkPortfolioPolicy), \
         patch.object(CycleEngine,'connect',timed):
        result=general.run(directory)
    directory=Path(directory).resolve()
    branches=branch_records(result)
    search=result.get('branch_portfolios',[{}])[0].get('search',{})
    selected=search.get('selected_plan')
    selected_rank=search.get('selected_branch_rank')
    last=search.get('visits',[])[-1] if search.get('visits') else None
    counts={'direct_visits_completed':sum(b['direct']['work_complete'] for b in branches),
        'direct_segments_resolved':sum(b['direct']['segment_resolved'] for b in branches),
        'direct_segments_passed':sum(b['direct']['segment_pass'] is True for b in branches),
        'direct_visits_started':sum(b['direct']['status']!='not_run' for b in branches),
        'IK_branches':len(branches),'RRT_visits':sum(len(b['RRT_visits']) for b in branches)}
    path=None if selected is None else {'branch_rank':selected_rank,
        'IK_id':branches[selected_rank-1]['IK_id'],
        'joint_waypoints_rad':[selected['legs'][0]['samples'][0]['joints_rad']]
            +[leg['samples'][-1]['joints_rad'] for leg in selected['legs']],
        'legs':len(selected['legs']),
        'sample_counts_per_leg':[len(leg['samples']) for leg in selected['legs']],
        'intermediate_points_rad':selected.get('evidence',{}).get('intermediate_points_rad',[])}
    summary={'schema':'case2_work_portfolio_P1_edge_direct_v2','evaluation_status':result['evaluation_status'],
        'completion':result.get('completion',search.get('completion')),
        'failure_reasons':result['failure_reasons'],'error':result.get('error'),
        'candidate_sha256':result.get('candidate_sha256'),'seed':result['seed'],
        'planning_policy':result['planning_policy'],'counts':counts,
        'computation':result['computation'],'search_computation':search.get('computation'),
        'search_wall_s':search.get('wall_time_s'),'runner_wall_s':result['runner_wall_time_s'],
        'replay':replay or {'wall_s':0.,'checks':0},'selected_path':path,
        'last_visit':None if last is None else {k:v for k,v in last.items() if k!='plan'},
        'last_measured_query':None if not result['queries'] else result['queries'][-1],
        'simulated_edge_duration_s':result['state']['time_s'],
        'cold_start_counts':result['cold_start_counts'],'inventory':result['inventory'],
        'inventory_commit_count':len(result['inventory_transitions']),
        'event_count':len(result['events']),'CAD':result.get('CAD'),'CAD_timeouts':result.get('CAD_timeouts'),
        'physical_attempts':1,'automatic_retries':0,
        'runner_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
    assert not result['events'] and not result['inventory_transitions']
    assert result['inventory']['P1']=='source' and len(result['connections'])<=1
    assert result['cold_start_counts']['archive_read_attempts']==0
    atomic_json(directory/'branches.json',branches)
    atomic_json(directory/'work_summary.json',summary)
    print(json.dumps({k:v for k,v in summary.items() if k not in ('last_measured_query','last_visit')},indent=2),flush=True)
    return result,summary


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory',type=Path,
        default=ROOT/'results/case2/cold_start/work_portfolio_P1_seed7_budget120')
    run(parser.parse_args().directory)
