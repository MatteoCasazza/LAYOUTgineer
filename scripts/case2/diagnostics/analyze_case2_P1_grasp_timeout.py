"""Offline P1 branch audit: stdlib only; never invokes simulation or planning."""
import argparse
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
RUN = ROOT/'results/case2/cold_start/work_portfolio_P1_complete_seed7_edge120_total600'
REFERENCE = ROOT/'results/case2/cycle_v2/general_evaluator_explicit_actions_DIRECT_seed7.json'


def analyze(run=RUN, reference=REFERENCE):
    run, reference = Path(run), Path(reference)
    result_path = run/'result.json'
    result = json.loads(result_path.read_text(encoding='utf-8'))
    ref = json.loads(reference.read_text(encoding='utf-8'))
    searches = {p['stage']: p['search'] for p in result['branch_portfolios'] if p['task']=='P1'}
    search = searches['grasp']
    assert result['evaluation_status']=='timeout' and search['completion']=='incomplete'
    assert ref['evaluation_status']=='pass'
    invariants = {k: result[k]==ref[k] for k in
                  ('candidate', 'candidate_sha256', 'initial_state', 'layout_materialization', 'timing_profile')}
    assert all(invariants.values()), invariants
    branches = []
    for rank, candidate in enumerate(search['branches'], 1):
        visits = [v for v in search['visits'] if v['branch_rank']==rank]
        direct = next(v for v in visits if v['phase']=='direct')
        evidence = direct['plan']['evidence']
        failed = evidence['attempted_edges'][0]['first_failed_sample']
        witness = evidence['first_collision_witness']
        assert failed is not None and direct['work_complete']
        assert failed['joints_rad']==witness['joints_rad']
        branches.append({'rank':rank, 'IK_id':candidate['id'], 'IK_seed':candidate.get('seed'),
            'joints_rad':candidate['joints_rad'], 'FK_residual':candidate.get('FK_residual'),
            'direct':{k:direct.get(k) for k in ('status','reason','work_complete','cost','wall_time_s',
                                               'quota_checks','progress_score')},
            'failed_sample_index':failed['sample_index'], 'alpha':failed['alpha'],
            'first_witness':{'joints_rad':witness['joints_rad'], 'TCP_world':witness['TCP_world'],
                             'piece_state':witness['piece_state'],
                             'unexpected':witness['collisions']['unexpected']},
            'endpoint_queries_recorded':sum(q['state']['robots']['Fanuc']['joints_rad']==candidate['joints_rad']
                                             for q in result['queries']),
            'RRT_visits':[{k:v.get(k) for k in ('round','quota_checks','quota_proposals','quota_nodes',
                'status','reason','work_complete','cost','proposals','expansions','wall_time_s')}
                for v in visits if v['phase']=='RRT']})
    comparisons = {}
    for stage in ('pre_grasp','grasp'):
        connection = next(c for c in ref['connections'] if c['task']=='P1' and c['to']==stage)
        q = connection['target_joints_rad']
        nearest = sorted(({'rank':i+1, 'IK_id':b['id'], 'distance_rad':math.dist(q,b['joints_rad']),
                            'max_abs_delta_rad':max(abs(x-y) for x,y in zip(q,b['joints_rad']))}
                           for i,b in enumerate(searches[stage]['branches'])), key=lambda x:x['distance_rad'])
        comparisons[stage] = {'reference_joints_rad':q, 'nearest_fresh_branches':nearest,
            'reference_legs':len(connection['search']['legs']),
            'reference_replay_checks':sum(len(leg['samples']) for leg in connection['replay']),
            'reference_motion_s':sum(leg['estimated_motion_time_s'] for leg in connection['replay'])}
    selected = searches['pre_grasp']['selected_branch_rank']
    cold_q = searches['pre_grasp']['branches'][selected-1]['joints_rad']
    ref_q = comparisons['pre_grasp']['reference_joints_rad']
    comparisons['pre_grasp'].update(selected_rank=selected,
        selected_IK_id=searches['pre_grasp']['branches'][selected-1]['id'], selected_joints_rad=cold_q,
        cold_minus_reference_rad=[x-y for x,y in zip(cold_q,ref_q)],
        selected_reference_distance_rad=math.dist(cold_q,ref_q))
    reference_rank = comparisons['pre_grasp']['nearest_fresh_branches'][0]['rank']
    ref_visit = next(v for v in searches['pre_grasp']['visits'] if v['branch_rank']==reference_rank)
    comparisons['pre_grasp']['reference_branch_HOME_direct'] = {
        'status':ref_visit['status'], 'cost':ref_visit['cost'],
        'unexpected':ref_visit['plan']['evidence']['first_collision_witness']['collisions']['unexpected'],
        'RRT_visits':sum(v['phase']=='RRT' and v['branch_rank']==reference_rank for v in searches['pre_grasp']['visits'])}
    rrts = [v for v in search['visits'] if v['phase']=='RRT']
    assert len(rrts)==1 and not rrts[0]['work_complete']
    return {'schema':'case2_P1_grasp_timeout_offline_v1',
        'input_sha256':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
                        for p in (result_path,reference)},
        'reference_use':'Diagnosis only; no evaluator, IK, planner, CAD or replay invoked',
        'invariants':invariants, 'branches':branches, 'comparison':comparisons,
        'RRT_completed_visits':sum(v['work_complete'] for v in rrts),
        'search':{k:v for k,v in search.items() if k not in ('branches','visits','selected_plan')},
        'inventory':result['inventory'], 'inventory_transitions':result['inventory_transitions'],
        'events':result['events'], 'computation':result['computation'],
        'terminal_endpoint_collision_status':'Unmeasured: no grasp candidate endpoint occurs in recorded queries',
        'causal_limit':'All direct continuations from selected pre-grasp collide. RRT incomplete; '
                       'no proof that this pre-grasp cannot reach a valid grasp. '
                       'Verified alternate chain demonstrates premature commitment loses a viable alternative.'}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=RUN/'grasp_timeout_offline_audit.json')
    args=parser.parse_args()
    report=analyze()
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print('rank IK direct_checks rejected_index alpha first_pairs_mm RRT')
    for row in report['branches']:
        contacts=row['first_witness']['unexpected']
        pairs=', '.join('/'.join(c['links'])+f" {c['minimum_distance_m']*1000:.9f}" for c in contacts)
        print(row['rank'],row['IK_id'],row['direct']['cost']['samples'],row['failed_sample_index'],
              f"{row['alpha']:.9f}",pairs,row['RRT_visits'])
    print('All invariants pass; RRT completed:',report['RRT_completed_visits'])
