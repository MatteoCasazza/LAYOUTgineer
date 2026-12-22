"""One RCP seed9 batch: frozen own g0/g1 selectors, latest feedback; economic gates only."""
import argparse
import copy
import json
import os
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import audit_rcp_v2_raw_refinement_v1 as old
from journal_windows_v2 import Journal,atomic_json
api,prior,wording=old.api,old.prior,old.proposed
VERSION='rcp_distinct_seed9_batch6_smoke_v1'
AUDIT=ROOT/'results/case2/offline/rcp_v2_g0_g1_raw_refinement_audit_20261023'
HISTORY_MARKER='\n\nOWN_RCP_SELECTOR_HISTORY_JSON\n'


def source():
    m=api.unseal(AUDIT/'manifest.json')
    for path,digest in m['code_sha256'].items():
        if prior.frozen.sha(ROOT/path)!=digest:raise ValueError('audited_code_changed')
    for name,digest in m['artifacts_sha256'].items():
        if prior.frozen.sha(AUDIT/name)!=digest:raise ValueError('audited_evidence_changed')
    for name,inventory in api.unseal(AUDIT/'source_inventories.json').items():
        if prior.frozen.campaign.history.inventory(ROOT/name)!=inventory:raise ValueError('historical_source_changed')
    prior.verify(old.G1)
    value=api.unseal(AUDIT/'audit.json');history=[]
    for generation in (0,1):
        for row in value[f'g{generation}']['rows']:
            history.append({'slot_id':f"rcp/g{generation}/s{row['slot']}",'generation':generation,
                'selector':row['raw_entry'],'candidate_sha256':row['candidate_sha256'],'raw_entry_sha256':row['raw_entry_sha256']})
    if len(history)!=12 or len({x['candidate_sha256'] for x in history})!=8:raise ValueError('history_binding')
    return history


def latest_feedback(history):
    receipt=api.unseal(old.G1/'api/B/result.json');rows=[]
    for i,entry in enumerate(receipt['batch_response']['slots']):
        result=api.unseal(old.G1/'slots'/str(i)/'result.json');gate=entry['gate'];stop=copy.deepcopy(result.get('first_stop'))
        row={'slot_id':f'rcp/g1/s{i}','selector':entry['selector'],'candidate_sha256':entry['candidate_sha256'],
            'duplicate_of':result['duplicate_of'],'category':result['category'],'domain':gate['domain'],
            'source_result_sha256':prior.frozen.sha(old.G1/'slots'/str(i)/'result.json'),'M':None,'J':None}
        if gate['admitted']:
            path=Path(result['compact_path'])
            if stop and not stop.get('phase'):
                portfolios=[(v,ref) for v,ref in prior.tail(path,'branch_portfolios') if v.get('task')==stop['task']]
                if portfolios:
                    portfolio,ref=portfolios[-1];costs=(portfolio.get('search') or {}).get('phase_costs',{})
                    attempted=[k for k,v in costs.items() if any(v.get(n,0)>0 for n in ('ik_trials','samples','segments'))]
                    if len(attempted)==1:stop.update(phase=attempted[0],waypoint_evidence={**ref,'field':'search.phase_costs'})
            if stop:stop['waypoint']=stop.get('phase')
            state=(result.get('checkpoint') or {}).get('state',{});passive='Fanuc' if (stop or {}).get('task') in ('P3','P6') else 'UR5e'
            row.update(first_stop=stop,evaluation_status=result.get('evaluation_status'),computation=result.get('computation'),
                first_measured_collision=result.get('first_measured_collision'),completed_action_ids=result.get('completed_action_ids'),
                compact_sha256=result.get('compact_sha256'),
                passive_robot_boundary_state={'robot':passive,'state':state.get('robots',{}).get(passive),
                    'checkpoint_sha256':(result.get('checkpoint') or {}).get('sha256'),
                    'scope':'Recorded last committed boundary; not the inferred state at a speculative stop.'},
                missing_data=['FK generation audit not extracted here; no zero-FK inference.','Passive TCP pose at exact speculative stop not supplied.'],
                interpretation='Search/time exhaustion is inconclusive. A measured rejected branch does not prove the whole layout impossible.')
        elif gate['category']=='reachability_rejected':
            cert=gate['reachability'];row.update(reachability_certificate=cert,first_stop={'task':cert['task'],'waypoint':cert['phase'],'reason':cert['reason']},
                interpretation='Necessary-condition rejection in the pinned model, distinct from collision and timeout.')
        else:row.update(first_stop=None,interpretation='Geometric domain rejection before physical search.')
        if result.get('J') is not None:raise ValueError('unexpected_complete_parent')
        rows.append(row)
    return {'version':VERSION+'_latest_own_feedback','method':'rcp','generation':1,'best':None,'outcomes':rows,
        'selector_history':history,'history_entries':12,'distinct_historical_candidates':8,
        'history_scope':'Only RCP g0/g1. All twelve exact selectors are visible; repeats retain both source IDs. Not solutions to copy.'}


def render(original,feedback):
    prefix,suffix=original.split(prior.MARKER,1);ctx,end=json.JSONDecoder().raw_decode(suffix)
    if ctx['generation']!=1 or not prefix.startswith('Generate batch 1:'):raise ValueError('source_prompt_generation')
    ctx.update(generation=2,previous_generation=feedback)
    value=prefix.replace('Generate batch 1:','Generate batch 2:',1)+prior.MARKER+json.dumps(ctx,sort_keys=True,separators=(',',':'))+suffix[end:]
    value=wording.apply(value)
    card_end=value.index('\n\n',value.index('OBSERVED_FAILURES_COMPACT_JSON\n')+len('OBSERVED_FAILURES_COMPACT_JSON\n'))
    block=HISTORY_MARKER+json.dumps({'method':'rcp','entries':feedback['selector_history'],'scope':'Avoid equality to EACH supplied selector; the same candidate may have multiple historical IDs.'},sort_keys=True,separators=(',',':'))
    value=value[:card_end]+block+value[card_end:]
    if 'Start without any supplied layout' in value:raise ValueError('initial_only_rule_in_refinement')
    return value


def code_hashes():
    return {**prior.hashes(),str(Path(old.__file__).relative_to(ROOT)):prior.frozen.sha(Path(old.__file__)),str(Path(__file__).relative_to(ROOT)):prior.frozen.sha(Path(__file__)),
        str(Path(wording.__file__).relative_to(ROOT)):prior.frozen.sha(Path(wording.__file__))}


def prepare(root,*,technical=False):
    root=Path(root).resolve()
    if root.exists():raise ValueError('fresh_root_required')
    prior.frozen.campaign.legacy.common.base.check_branch();history=source();feedback=latest_feedback(history)
    payload=api.read(old.G1/'api/requests/B.json');payload['contents'][0]['text']=render(payload['contents'][0]['text'],feedback);payload['config']['seed']=9
    root.mkdir(parents=True);(root/'journal').mkdir();(root/'slots').mkdir()
    api.seal(root/'selector_history.json',history);api.seal(root/'feedback.json',feedback)
    (root/'prompt.txt').write_bytes(payload['contents'][0]['text'].encode())
    (root/'feedback_readable.json').write_bytes(json.dumps(feedback,indent=2,ensure_ascii=False).encode())
    inventories={str(p.relative_to(ROOT)):prior.frozen.campaign.history.inventory(p) for p in (prior.SMOKE,prior.CYCLES,old.G1,AUDIT)}
    api.seal(root/'source_inventories.json',inventories)
    api.create(root/'api',{'B':payload},technical=technical,provenance={'source_sha256':{str((p/'manifest.json').relative_to(ROOT)):prior.frozen.sha(p/'manifest.json') for p in (old.G1,AUDIT)}})
    baseline=api.unseal(old.G1/'manifest.json')
    m={'version':VERSION,'refinement_version':wording.VERSION,'method':'rcp','technical_fake_only':technical,
        'generation':2,'generation_seed':9,'planning_seed_reference_only':7,'proposal_slots':6,'logical_request_cap':1,
        'attempt_cap':2,'retry_only_status':503,'retry_400':False,'physical_evaluations':0,'IK_trials':0,
        'model':payload['model'],'temperature':payload['config']['temperature'],'PNG_sha256':baseline['PNG_sha256'],
        'schema_sha256':baseline['schema_sha256'],'reference_budgets_not_invoked':{'edge_s':120,'task_s':600,'candidate_s':1800},
        'history_entries':12,'distinct_historical_candidates':8,'best':None,'M':None,'J':None,'code_sha256':code_hashes(),
        'inputs':{str(p.relative_to(root)):prior.frozen.sha(p) for p in (root/'selector_history.json',root/'feedback.json',root/'feedback_readable.json',root/'prompt.txt',root/'source_inventories.json',root/'api/manifest.json',root/'api/requests/B.json')},
        'accounting':'Every invalid/duplicate/missing slot consumes one reservation; terminal API error consumes six reservations but zero model proposals. Extras archived, not selected.',
        'metrics':'New vs g0 and g1 uses decoded candidate hash (ten poses + order). Decode-invalid slots have unknown novelty, not new. Distinct count includes decoded out-of-domain selectors; gate pass is separate.',
        'stop':'Exactly one logical batch; parsing, duplicate comparison and unchanged economic gates only. No IK, paths, CAD, physical evaluator, refinement or replacement.',
        'resume':'Closed API receipts never recalled. Ambiguous send intent is not resent. Report/slot publication is reconstructible from the same receipt.',
        'causal_limit':'Both generation seed and refinement instruction differ from g1. No change can be attributed with certainty to wording alone.'}
    api.seal(root/'manifest.json',m);Journal(root/'journal').write('preregistered',event_key='prepared',slots=6,history_entries=12)
    atomic_json(root/'progress.json',{'state':'preregistered','slots_consumed':0,'pending':list(range(6)),'API_attempts':0,'physical_evaluations':0})
    verify(root);return m


def verify(root):
    root=Path(root).resolve();m=api.unseal(root/'manifest.json')
    if m['version']!=VERSION or m['code_sha256']!=code_hashes():raise ValueError('code_integrity')
    if (m['generation_seed'],m['proposal_slots'],m['physical_evaluations'])!=(9,6,0):raise ValueError('scope_integrity')
    for name,digest in m['inputs'].items():
        if prior.frozen.sha(root/name)!=digest:raise ValueError('input_integrity')
    for name,inventory in api.unseal(root/'source_inventories.json').items():
        if prior.frozen.campaign.history.inventory(ROOT/name)!=inventory:raise ValueError('historical_source_changed')
    api.verify(root/'api')
    if (root/'report.json').exists():
        receipt=api.unseal(root/'api/B/result.json');expected=summarize(receipt,api.unseal(root/'selector_history.json'))
        if api.unseal(root/'report.json')!=expected:raise ValueError('report_binding')
    for path in (root/'slots').glob('*/result.json'):
        if not (root/'api/B/result.json').exists():raise ValueError('slot_without_API_receipt')
        expected=summarize(api.unseal(root/'api/B/result.json'),api.unseal(root/'selector_history.json'))['rows'][int(path.parent.name)]
        if api.unseal(path)!=expected:raise ValueError('slot_binding')
    log=root/'journal/progress.jsonl'
    if log.exists() and not (root/'journal/journal_pending.json').exists():
        _,_,last=Journal._prefix(None,log.read_bytes())
        if last!=api.read(root/'journal/status.json')['last_progress']:raise ValueError('journal_integrity')
    return m


def summarize(receipt,history):
    by_generation={g:{r['candidate_sha256'] for r in history if r['generation']==g} for g in (0,1)}
    seen={};rows=[]
    for i,entry in enumerate(receipt['batch_response']['slots']):
        h=entry.get('candidate_sha256');matches=[x['slot_id'] for x in history if h and x['candidate_sha256']==h]
        row={**copy.deepcopy(entry),'slot_id':f'rcp/g2/s{i}','slot':i,'historical_matches':matches,
             'new_vs_g0':h not in by_generation[0] if h else None,'new_vs_g1':h not in by_generation[1] if h else None,
             'new_vs_both':not matches if h else None,'duplicate_of_current_batch':seen.get(h) if h else None,
             'gate_pass':bool((entry.get('gate') or {}).get('admitted')),'physical_evaluations':0,'M':None,'J':None}
        if h:seen.setdefault(h,i)
        rows.append(row)
    if len(rows)!=6:raise ValueError('six_closed_slots_required')
    hashes=[x['candidate_sha256'] for x in rows if x.get('candidate_sha256')]
    return {'version':VERSION,'HTTP_status':receipt.get('status'),'JSON_parsing':receipt['batch_response'].get('JSON_parsing'),
        'six_selectors':receipt['batch_response'].get('six_selectors'),'slots_consumed':6,'pending':[],
        'model_entries_received':receipt['batch_response'].get('model_entries_received'),'extra_entries':receipt['batch_response'].get('extra_entries',[]),
        'decoded_slots':len(hashes),'new_vs_g0':sum(x['new_vs_g0'] is True for x in rows),'new_vs_g1':sum(x['new_vs_g1'] is True for x in rows),
        'new_vs_both':sum(x['new_vs_both'] is True for x in rows),'novelty_unknown_slots':6-len(hashes),
        'distinct_new_candidates_vs_both':len(set(hashes)-(by_generation[0]|by_generation[1])),
        'distinct_decoded_selectors':len(set(hashes)),'all_six_mutually_distinct':len(hashes)==len(set(hashes))==6,
        'duplicate_slots_within_batch':sum(x['duplicate_of_current_batch'] is not None for x in rows),
        'historical_duplicate_slots':sum(bool(x['historical_matches']) for x in rows),'gate_pass_count':sum(x['gate_pass'] for x in rows),
        'categories':{c:sum(x['category']==c for x in rows) for c in sorted({x['category'] for x in rows})},
        'physical_evaluations':0,'IK_trials':0,'M':None,'J':None,'rows':rows,
        'causal_limit':'Seed changed to 9 as well as wording. No causal attribution to instruction alone.'}


def publish(path,value):
    if path.exists():
        if api.unseal(path)!=value:raise ValueError('immutable_publication_conflict')
    else:api.seal(path,value)


def run(root,*,technical=False,sender=None,after_transport=None,after_slot=None,sleep=None):
    root=Path(root).resolve();m=verify(root)
    if m['technical_fake_only']!=technical:raise ValueError('fake_live_separation')
    if sender is None:
        if not (root/'api/B/result.json').exists() and 'GEMINI_API' not in os.environ:raise ValueError('credential_absent_no_calls')
        sender=lambda p:api.sdk_call(p,secret=os.environ['GEMINI_API'])
    with api.lock(root):
        journal=Journal(root/'journal');journal.recover()
        options={'sleep':sleep} if sleep else {}
        transport=api.run(root/'api',sender,technical=technical,**options)
        if not (root/'api/B/result.json').exists():return {'transport':transport,'slots_consumed':0,'pending':list(range(6)),'physical_evaluations':0}
        if after_transport:after_transport()
        receipt=api.unseal(root/'api/B/result.json');value=summarize(receipt,api.unseal(root/'selector_history.json'))
        known={json.loads(x).get('event_key') for x in (root/'journal/progress.jsonl').read_text().splitlines()}
        for row in value['rows']:
            i=row['slot'];publish(root/'slots'/str(i)/'result.json',row)
            if after_slot:after_slot(i)
            if f'closed_{i}' not in known:journal.write('slot_closed',event_key=f'closed_{i}',slot=i,category=row['category'])
        publish(root/'report.json',value)
        accounting={'API_attempt_receipts':len(list((root/'api/B').glob('attempt_*_receipt.json'))),
            'API_attempts_started':len(list((root/'api/B').glob('attempt_*_intent.json'))),
            'API_attempt_wall_s':sum(api.unseal(p).get('wall_s',0) for p in (root/'api/B').glob('attempt_*_receipt.json'))}
        publish(root/'API_accounting.json',accounting);atomic_json(root/'progress.json',{k:v for k,v in value.items() if k!='rows'})
        verify(root)
        print(json.dumps({k:v for k,v in value.items() if k not in ('rows','extra_entries')}),flush=True)
        return value


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','resume'));p.add_argument('--root',type=Path,required=True);p.add_argument('--execute',action='store_true');args=p.parse_args()
    if args.mode=='prepare':prepare(args.root);print(json.dumps({'state':'preregistered','slots_consumed':0,'seed':9,'physical_evaluations':0}))
    elif args.mode=='verify':verify(args.root);print(json.dumps({'integrity':'PASS','API_calls_in_this_command':0,'physical_evaluations':0}))
    else:
        if not args.execute:p.error('--execute required')
        run(args.root)
