"""Offline artifact comparison; stdlib only, no PyBullet/IK/CAD imports or calls."""
import argparse
import ast
import hashlib
import json
import math
from pathlib import Path

ROOT=Path(__file__).resolve().parents[3]
DEFAULT_PASS=ROOT/'results/case2/cold_start/general_portfolio_P1_seed7_budget120'
DEFAULT_FAIL=ROOT/'results/case2/cold_start/general_portfolio_P1_complete_seed7_edge120_total600'


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def load(path):
    return json.loads(path.read_text(encoding='utf-8'))


def progress_rows(directory):
    return [json.loads(line) for line in (directory/'progress.jsonl').read_text(encoding='utf-8').splitlines()]


def prefix_count(a,b):
    return next((i for i,(x,y) in enumerate(zip(a,b)) if x!=y),min(len(a),len(b)))


def visit_row(v):
    return {k:v.get(k) for k in ('branch_rank','branch_id','IK_seed','search_seed','round',
        'quota_wall_s','quota_samples','status','reason','wall_time_s','cost','progress_score')}


def alpha_for(q,a,b):
    k=max(range(len(q)),key=lambda i:abs(b[i]-a[i]))
    alpha=(q[k]-a[k])/(b[k]-a[k])
    if max(abs(x-((1-alpha)*y+alpha*z)) for x,y,z in zip(q,a,b))>1e-13:
        raise ValueError('Sample is not on recorded linear leg')
    return alpha


def analyze(pass_dir,fail_dir):
    directories=[Path(pass_dir).resolve(),Path(fail_dir).resolve()]
    reports=[load(d/'result.json') for d in directories]
    envelopes=[load(d/'boundary.json') for d in directories]
    checkpoints=[e['payload'] for e in envelopes]
    assert all(e['sha256']==digest(e['payload']) for e in envelopes)
    ids=[c['identity'] for c in checkpoints]
    searches=[r['branch_portfolios'][0]['search'] for r in reports]
    logs=[progress_rows(d) for d in directories]
    a,b=reports;sa,sb=searches
    assert a['evaluation_status']=='diagnostic_edge_pass' and b['evaluation_status']=='path_search_exhausted'
    invariants={
        'candidate_hash_equal':a['candidate_sha256']==b['candidate_sha256']==digest(a['candidate'])==digest(b['candidate']),
        'candidate_equal':a['candidate']==b['candidate'],
        'initial_state_equal':a['initial_state']==b['initial_state'],
        'layout_materialization_equal':a['layout_materialization']==b['layout_materialization'],
        'domain_input_hashes_equal':ids[0]['domain_input_sha256']==ids[1]['domain_input_sha256'],
        'CAD_input_hashes_equal':ids[0]['CAD_input_sha256']==ids[1]['CAD_input_sha256'],
        'timing_profile_equal':a['timing_profile']==b['timing_profile'],
        'policy_equal':a['planning_policy']==b['planning_policy'],
        'IK_rows_exact_equal':sa['branches']==sb['branches'],
        'search_seed_equal':a['seed']==b['seed']==sa['seed']==sb['seed']==7,
        'portfolio_budget_equal':sa['budget']==sb['budget'],
        'reference_absent':all(r['trajectory_reference'] is None for r in reports),
        'no_archive_reads':all(r['cold_start_counts']['archive_read_attempts']==0 for r in reports)}
    assert all(invariants.values()),invariants
    ha,hb=[x['runtime_sha256'] for x in ids]
    common=ha.keys()&hb.keys()
    runtime_changed=[k for k in sorted(common) if ha[k]!=hb[k]]
    assert not runtime_changed
    current_hash_mismatches=[k for k in sorted(ha.keys()|hb.keys())
        if hashlib.sha256(Path(k).read_bytes()).hexdigest()!=(hb.get(k) or ha[k])]
    assert not current_hash_mismatches,current_hash_mismatches
    source_hashes={str(Path(k).relative_to(ROOT)):ha[k] for k in sorted(common)
                   if Path(k).parent==ROOT/'src/thesis/benchmarks' or 'task_frames' in Path(k).parts}
    runtime_extra={'pass_only':sorted(ha.keys()-hb.keys()),'fail_only':sorted(hb.keys()-ha.keys())}
    all_input_files={n:h for identity in ids for field in ('domain_input_sha256','CAD_input_sha256')
                     for n,h in identity[field].items()}
    assert all(hashlib.sha256((ROOT/n).read_bytes()).hexdigest()==h for n,h in all_input_files.items())

    # Full physical query records, not just q. Only the measured duration is excluded.
    physical=[[{k:v for k,v in q.items() if k!='wall_time_s'} for q in r['queries']] for r in reports]
    shared_queries=prefix_count(*physical)
    firsts=[s['visits'][0] for s in searches]
    attempts=[v['plan']['evidence']['attempted_edges'] for v in firsts]
    shared_legs=prefix_count(*attempts)
    interrupted=attempts[1][shared_legs]
    assert shared_legs==3 and shared_queries==69
    assert attempts[0][3]['from_joints_rad']==interrupted['from_joints_rad']
    assert attempts[0][3]['to_joints_rad']==interrupted['to_joints_rad']
    counts=[v['cost']['samples'] for v in firsts]
    assert counts==[76,67]
    last_fail_query=reports[1]['queries'][2+counts[1]-1]
    intervals=attempts[0][3]['interval_count']
    cut_alpha=alpha_for(last_fail_query['state']['robots']['Fanuc']['joints_rad'],
                         interrupted['from_joints_rad'],interrupted['to_joints_rad'])
    first_divergence={'visit_1based':1,'branch_rank':1,'IK_id':25,
        'pass':visit_row(firsts[0]),'fail':visit_row(firsts[1]),
        'pass_effective_RRT_budget':firsts[0]['plan']['evidence']['budget'],
        'fail_effective_RRT_budget':firsts[1]['plan']['evidence']['budget'],
        'identical_complete_legs_before_cutoff':shared_legs,
        'interrupted_leg_1based':4,'interrupted_leg_intervals':intervals,
        'fail_last_measured_sample_index_reconstructed':round(cut_alpha*intervals),
        'fail_last_measured_alpha_reconstructed':cut_alpha,
        'identical_physical_queries_before_sequence_divergence':shared_queries,
        'first_different_query_index_0based':shared_queries,
        'pass_next_q':a['queries'][shared_queries]['state']['robots']['Fanuc']['joints_rad'],
        'fail_next_q':b['queries'][shared_queries]['state']['robots']['Fanuc']['joints_rad'],
        'interpretation':'FAIL exhausts visit during RRT extension; next query belongs to next IK branch. Not a geometry disagreement.'}

    per_run=[]
    for directory,r,s,rows in zip(directories,reports,searches,logs):
        starts=[x for x in rows if x.get('message','').startswith('case2_cycle_v2 branch_visit_start ')]
        dones=[x for x in rows if x.get('message','').startswith('case2_cycle_v2 branch_visit_done ')]
        first_start,first_done=starts[0],dones[0]
        anchor=first_start['cost']['wall_time_s']-first_start['edge_cost']['wall_time_s']
        first_round=s['visits'][:22]
        ranked=sorted(first_round,key=lambda v:(v['progress_score'],v['branch_rank']))
        second_round=[v for v in s['visits'] if v['round']==2]
        assert [v['branch_rank'] for v in second_round]==[v['branch_rank'] for v in ranked[:len(second_round)]]
        extra_rows=rows[rows.index(first_start)+1:rows.index(first_done)]
        per_run.append({'directory':str(directory),'task_budget':r['budget']['task'],
            'candidate_budget':r['budget']['candidate'],'edge_budget':r['planning_policy']['edge'],
            'first_visit_start_candidate_elapsed_s':first_start['cost']['wall_time_s'],
            'first_visit_start_edge_elapsed_s':first_start['edge_cost']['wall_time_s'],
            'candidate_to_edge_origin_offset_estimate_s':anchor,
            'first_visit_start_search_available_s':min(
                r['budget']['candidate']['max_wall_time_s']-first_start['cost']['wall_time_s'],
                r['planning_policy']['edge']['max_wall_time_s']-first_start['edge_cost']['wall_time_s'])-18.,
            'first_visit_internal_extra_records':[x['kind'] for x in extra_rows],
            'log_kind_counts':{k:sum(x['kind']==k for x in rows) for k in sorted({x['kind'] for x in rows})},
            'same_first_67_scene_checks_wall_s':sum(q['wall_time_s'] for q in r['queries'][2:69]),
            'round1_ranking':[visit_row(v) for v in ranked],
            'visits':[visit_row(v) for v in s['visits']],
            'search_wall_s':s['wall_time_s'],'candidate_wall_s':r['computation']['wall_time_s'],
            'outcome':r['evaluation_status'],'search_reason':s['reason']})

    branch11=[]
    for r,s in zip(reports,searches):
        visits=[v for v in s['visits'] if v['branch_rank']==11]
        row={'IK_candidate':s['branches'][10],'visits':[]}
        for v in visits:
            leg=v['plan']['evidence']['attempted_edges'][0]
            n=max(10,math.ceil(max(abs(x-y) for x,y in zip(leg['from_joints_rad'],leg['to_joints_rad']))/.025))
            last=leg['samples'][-1]
            fraction=alpha_for(last['joints_rad'],leg['from_joints_rad'],leg['to_joints_rad'])
            row['visits'].append({**visit_row(v),'direct_intervals':n,'direct_required_checks':n+1,
                'last_returned_sample_index_reconstructed':round(fraction*n),
                'last_returned_alpha_reconstructed':fraction,
                'recorded_free_samples':len(leg['samples']),
                'nonfree_recorded_samples':sum(not q['collision_free'] for q in leg['samples'])})
        branch11.append(row)
    assert branch11[0]['IK_candidate']==branch11[1]['IK_candidate']
    legs11=[next(v for v in s['visits'] if v['branch_rank']==11)['plan']['evidence']['attempted_edges'][0]
            for s in searches]
    assert legs11[0]['from_joints_rad']==legs11[1]['from_joints_rad']
    assert legs11[0]['to_joints_rad']==legs11[1]['to_joints_rad']
    shared11=prefix_count(legs11[0]['samples'],legs11[1]['samples'])
    assert shared11==min(len(leg['samples']) for leg in legs11)
    # Parse the documented generator seed without importing the physics module.
    tree=ast.parse((ROOT/'src/thesis/benchmarks/case2_endpoint_ik.py').read_text(encoding='utf-8'))
    assignment=next(n for n in tree.body if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='SEARCH' for t in n.targets))
    fanuc_seed=next(ast.literal_eval(v) for k,v in zip(assignment.value.keys,assignment.value.values)
                    if isinstance(k,ast.Constant) and k.value=='fanuc_rng_seed')
    provenance={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for d in directories
        for p in (d/'result.json',d/'boundary.json',d/'progress.jsonl')}
    return {'schema':'case2_P1_PASS_FAIL_offline_comparison_v1','offline_only':True,
        'invariants':invariants,'source_artifact_sha256':provenance,'candidate_sha256':a['candidate_sha256'],
        'fanuc_IK_generator_seed':fanuc_seed,'IK_order_ids':[c['id'] for c in sa['branches']],
        'common_runtime_hash_mismatches':runtime_changed,'runtime_extra':runtime_extra,
        'verified_common_source_and_frame_hashes':source_hashes,'scene_frame_evidence':{
            'initial_both_robots_tools_parts_inventory_exact_equal':True,
            'layout_materialization':a['layout_materialization'],
            'domain_and_CAD_hashes_exact_equal':True,'frame_config_hashes_exact_equal':True,
            'limitation':'Per-run waypoint target matrices are not separately serialized; identity is established by common code/input hashes, equal FK-checked IK rows and the identical measured physical prefix.'},
        'first_search_execution_divergence':first_divergence,'runs':per_run,'branch11':branch11,
        'branch11_identical_recorded_direct_prefix_samples':shared11,
        'causal_limit':'Logs show timing/coverage-driven divergence and additional FAIL instrumentation. They do not isolate I/O overhead from CPU/OS scheduling; no claim that logging alone caused it.'}


def markdown(report):
    a,b=report['runs'];lines=['# Confronto offline P1: PASS e FAIL','',
        'Nessuna simulazione, IK o query CAD eseguita. Dati letti dagli artefatti salvati.',
        '', '## Identità e prima divergenza','',
        'Candidato, stato iniziale, input/frame, righe IK e ordine ID sono identici. '
        'La prima visita ha in entrambi quota 3 s / 128 controlli e seed 7; il PASS arriva '
        'a 76 controlli, il FAIL a 67. I primi tre tratti sono identici; il FAIL interrompe '
        'il quarto. Le prime 69 query fisiche, escluso il wall time, coincidono esattamente. '
        'Alla query 69 (indice da zero), il PASS continua la seconda estensione RRT e il '
        'FAIL è già tornato a HOME per il ramo IK successivo.',
        '', '## Visite: quota wall, costo wall e controlli','',
        '| Visita | Round | Rango/ID PASS | Rango/ID FAIL | Quota s PASS/FAIL | Wall s PASS/FAIL | Controlli PASS/FAIL |',
        '|---:|---:|---:|---:|---:|---:|---:|']
    for i,(x,y) in enumerate(zip(a['visits'],b['visits']),1):
        lines.append(f"| {i} | {x['round']} | {x['branch_rank']}/{x['branch_id']} | {y['branch_rank']}/{y['branch_id']} | {x['quota_wall_s']:.6f}/{y['quota_wall_s']:.6f} | {x['wall_time_s']:.6f}/{y['wall_time_s']:.6f} | {x['cost']['samples']}/{y['cost']['samples']} |")
    lines+=['','Le prime 22 visite hanno anche quota campioni identica: 128. Le ultime tre '
        'hanno quota 768. Ogni visita riparte dal seed 7; il seed numerico IK è l’ID '
        'riportato. Tutti gli stop di quota sono `branch_slice_max_wall_time_s`, salvo '
        'l’ultima visita PASS, conclusa con `direct_connection_passed`.',
        '', '## Ramo 11 / IK 14','',
        'Stessi giunti, FK, seed e diretto iniziale; copertura diversa. PASS: 74 controlli '
        'nella prima visita, poi una seconda visita da 7.9581249 s che completa il diretto '
        'in 6.5151000 s / 123 controlli. FAIL: 66 controlli nella sola prima visita, '
        'nessun approfondimento. La seconda passata ordina PASS 17→19→11, FAIL 16→20→17. '
        'Il ramo 11 non è stato sottoposto allo stesso esperimento complessivo.',
        '', '## Timer e strumentazione','']
    for label,r in [('PASS',a),('FAIL',b)]:
        lines.append(f"- {label}: al primo avvio visita, candidato {r['first_visit_start_candidate_elapsed_s']:.9f} s, "
            f"edge {r['first_visit_start_edge_elapsed_s']:.9f} s; residuo ricerca dopo riserva "
            f"{r['first_visit_start_search_available_s']:.9f} s. Budget candidato "
            f"{r['candidate_budget']['max_wall_time_s']} s, task {r['task_budget']['max_wall_time_s']} s, edge 120 s.")
    lines+=['','La riserva è identica: 18 s / 600 controlli. Il timer candidato parte prima '
        'di dominio/identità/scena; il timer edge parte dopo lo stato iniziale, prima della '
        'nuova IK. Nel PASS il candidato a 120 s limita il residuo; nel FAIL a 600 s '
        'limita l’edge a 120 s. Il FAIL ha quindi circa 3.09 s in più per cercare, non meno.',
        '', 'Il FAIL aggiunge heartbeat e log dei campioni rifiutati con fsync/status atomico. '
        'Nella prima visita sono registrati due `rejected_sample`, assenti nel runner PASS. '
        f"Le stesse prime 67 query richiedono nel checker {a['same_first_67_scene_checks_wall_s']:.9f} s PASS "
        f"e {b['same_first_67_scene_checks_wall_s']:.9f} s FAIL: cambia anche il tempo del checker, "
        'quindi i log non permettono di attribuire tutta la differenza all’I/O.',
        '', 'Diagnosi: quota wall → prefisso controllato diverso → punteggio diverso → '
        'priorità di approfondimento diversa → ramo 11 non approfondito nel FAIL → '
        '`search_wall_reserve_reached`. Nessuna divergenza geometrica nel prefisso comune '
        'e nessuna prova di impossibilità fisica. Budget, tolleranze e collisioni invariati '
        'durante questa analisi. Dettagli esatti, hash e limiti probatori nel JSON associato.','']
    return '\n'.join(lines)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pass-directory',type=Path,default=DEFAULT_PASS)
    parser.add_argument('--fail-directory',type=Path,default=DEFAULT_FAIL)
    parser.add_argument('--output-directory',type=Path,
        default=ROOT/'results/case2/cold_start/P1_PASS_FAIL_offline_comparison_v1')
    args=parser.parse_args();output=args.output_directory.resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results/case2'):
        raise ValueError('New output directory under results/case2 required')
    result=analyze(args.pass_directory,args.fail_directory)
    output.mkdir(parents=True)
    (output/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    (output/'comparison.md').write_text(markdown(result),encoding='utf-8')
    print(json.dumps({'invariants':result['invariants'],
        'first_divergence':result['first_search_execution_divergence'],
        'output_directory':str(output)},indent=2))
