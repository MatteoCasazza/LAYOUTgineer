"""One isolated RCP-v2 refinement batch; immutable six-outcome provenance, cold evaluations."""
import argparse
import base64
import copy
import json
import os
from pathlib import Path
import sys
import time
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import evaluate_rcp_v2_admitted_v1 as prior
api,smoke,frozen,pilot=prior.api,prior.smoke,prior.frozen,prior.pilot
from journal_windows_v2 import Journal,atomic_json
VERSION='rcp_v2_one_refinement_generation_v1'
SMOKE=prior.SOURCE
CYCLES=ROOT/'results/case2/diagnostic/rcp_v2_admitted_014_full_cycles_seed7_20261023'
MARKER='\n\nREFINEMENT_CONTEXT_JSON\n'


def hashes():
    return {**prior.hashes(),str(Path(__file__).relative_to(ROOT)):frozen.sha(Path(__file__))}


def tail(path,field):
    value=api.read(path)['payload']
    for ref in value['fields'].get(field,{}).get('tail',[]):
        chunk=api.read(pilot.store._verify(path,ref))
        if chunk.get('field')!=field:raise ValueError('tail_field_mismatch')
        for index,row in enumerate(chunk['rows']):yield row,{'object_sha256':ref['sha256'],'row_index':index}


def feedback_from(smoke_report,physical):
    rows=[]
    for source in smoke_report['rows']:
        b=source['basis'];i=b['index'];entry=b['response_entry'];gate=entry['gate']
        row={'slot_id':f'rcp/g0/s{i}','candidate_sha256':b['candidate_sha256'],
             'selector':entry['selector'],'duplicate_of':entry.get('duplicate_of'),
             'category':gate['category'],'M':None,'J':None}
        if not gate['admitted']:
            row.update(domain=gate['domain'],reachability_certificate=gate.get('reachability'))
            if gate['category']=='reachability_rejected':
                cert=gate['reachability'];row['first_stop']={'task':cert['task'],'waypoint':cert['phase'],'reason':cert['reason']}
                row['interpretation']='Necessary-condition rejection in the pinned UR5e model; not a collision or a timeout.'
            else:row['interpretation']='Geometric domain rejection, before physical search.'
        else:
            p=physical[i];stop=copy.deepcopy(p['first_stop']);path=Path(p['compact_path'])
            if not stop.get('phase'):
                # No fabricated waypoint: use the failed portfolio's actually charged phase.
                portfolios=[(v,ref) for v,ref in tail(path,'branch_portfolios') if v.get('task')==stop['task']]
                if portfolios:
                    portfolio,ref=portfolios[-1];costs=(portfolio.get('search') or {}).get('phase_costs',{})
                    attempted=[k for k,v in costs.items() if any(v.get(n,0)>0 for n in ('ik_trials','samples','segments'))]
                    if len(attempted)==1:stop.update(phase=attempted[0],waypoint_evidence={**ref,'field':'phase_costs'})
            row.update(category='search_inconclusive',first_stop={**stop,'waypoint':stop.get('phase')},
                completed_action_ids=p['completed_action_ids'],evaluation_status=p['evaluation_status'],
                computation=p['computation'],first_measured_collision=p.get('first_measured_collision'),
                collision_scope='A measured rejected branch is not proof that the whole layout is impossible.',
                interpretation='Timeout, temporal reserve or exhausted work rounds remain inconclusive; no complete-cycle score.',
                source_result_sha256=frozen.sha(CYCLES/'slots'/str(i)/'result.json'),compact_sha256=p['compact_sha256'])
            bundle=frozen.summarize_bundle(path)
            row['FK_generation_audits']=[{k:a.get(k) for k in ('task','stage','IK_trials','FK_checks','FK_rejected','accepted','complete')}
                                         for a in bundle['audits'] if a.get('task')==stop['task']]
            cp=p.get('checkpoint');state=(cp or {}).get('state',{})
            robot='Fanuc' if stop['task'] in ('P3','P6') else 'UR5e'
            row['passive_robot_boundary_state']={'robot':robot,'state':state.get('robots',{}).get(robot),
                'scope':'Recorded last committed checkpoint boundary; not an inferred pose at speculative stop.',
                'checkpoint_sha256':(cp or {}).get('sha256')}
            row['missing_data']=['passive TCP world pose at the exact stop is not reported here']
            if not row['FK_generation_audits']:row['missing_data'].append('FK generation audit for the stopped task is absent; no zero-FK claim inferred')
        rows.append(row)
    if len(rows)!=6:raise ValueError('six_feedback_outcomes_required')
    return {'version':VERSION+'_feedback','method':'rcp','generation':0,'best':None,'outcomes':rows,
        'rules':['Only own six g0 outcomes; no supplied nominal layout or feasible parent.',
          'Endpoint/FK acceptance and branch collision are local observations, not complete-layout feasibility.',
          'All six new responses consume slots, including invalids and duplicates; no repair or replacement.',
          'Duplicate inconclusive candidates are evaluated cold again if admitted; no timeout cache.']}


def render_prompt(original,feedback):
    prefix,suffix=original.split(MARKER,1)
    previous,end=json.JSONDecoder().raw_decode(suffix)
    if previous['generation']!=0 or not prefix.startswith('Generate batch 0:'):raise ValueError('source_generation')
    context={**previous,'generation':1,'previous_generation':feedback}
    return prefix.replace('Generate batch 0:','Generate batch 1:',1)+MARKER+json.dumps(context,sort_keys=True,separators=(',',':'))+suffix[end:]


def prepare(root,*,technical=False):
    root=Path(root).resolve()
    if root.exists():raise ValueError('fresh_root_required')
    frozen.campaign.legacy.common.base.check_branch();prior.verify(CYCLES)
    _,source=prior.source_audit();physical={i:api.unseal(CYCLES/'slots'/str(i)/'result.json') for i in (0,1,4)}
    if any(p.get('J') is not None for p in physical.values()):raise ValueError('unexpected_complete_parent')
    feedback=feedback_from(source,physical);payload=api.read(SMOKE/'api/requests/B.json')
    payload['contents'][0]['text']=render_prompt(payload['contents'][0]['text'],feedback);payload['config']['seed']=8
    root.mkdir(parents=True);(root/'slots').mkdir();(root/'journal').mkdir()
    inventories={str(p.relative_to(ROOT)):frozen.campaign.history.inventory(p) for p in (SMOKE,CYCLES)}
    api.seal(root/'source_inventories.json',inventories);api.seal(root/'feedback.json',feedback)
    api.save(root/'prompt.json',{'text':payload['contents'][0]['text']})
    (root/'feedback_readable.txt').write_text(json.dumps(feedback,ensure_ascii=False,indent=2),encoding='utf-8')
    api.create(root/'api',{'B':payload},technical=technical,provenance={'source_sha256':{str((p/'manifest.json').relative_to(ROOT)):frozen.sha(p/'manifest.json') for p in (SMOKE,CYCLES)}})
    blob=next(x['inline_data'] for x in payload['contents'] if 'inline_data'in x)
    m={'version':VERSION,'technical_fake_only':technical,'generation':1,'proposal_slots':6,'logical_requests':1,
       'generation_seed':8,'planning_seed':7,'model':payload['model'],'temperature':payload['config']['temperature'],
       'PNG_sha256':api.digest(base64.b64decode(blob['data_base64'])),'schema_sha256':smoke.batch.sha(payload['config']['responseSchema']),
       'source_generations_imported_as_proposals':0,'best_at_start':None,'execution_order':list(range(6)),
       'source_candidate_hashes':[r['basis']['candidate_sha256'] for r in source['rows']],
       'validator':pilot.validator_contract(),'code_sha256':hashes(),
       'inputs':{str(p.relative_to(root)):frozen.sha(p) for p in (root/'source_inventories.json',root/'feedback.json',root/'feedback_readable.txt',root/'prompt.json',root/'api/manifest.json',root/'api/requests/B.json')},
       'budgets':{'edge_s':120,'task_s':600,'candidate_s':1800,'maximum_physical_allocations_s':10800},
       'wall_limit':'Native cooperative per-candidate limits; at most 3 hours allocated physical search plus API/export/audit overhead, not a hard global wall cap.',
       'retry':'One logical request, 503 retry at most once; no 400 retry; ambiguous send never resent.',
       'slot_policy':'Invalid, missing, API-error and duplicate slots consumed without replacement. Admitted duplicates receive one fresh evaluation, no cache of inconclusive results.',
       'crash_policy':'Unsealed physical start becomes terminal infrastructure_error without re-evaluation; explicit resume continues only pending slots.',
       'scope':'One new generation only; each admitted candidate cold native evaluator, original allocation/order/parking, trajectory_reference=None; compact exports, checkpoint v2 and witnesses.',
       'M_J':'Only verified full native PASS; J=.5*M/88.982300522+.5*A/1.286034758 without clamping.'}
    api.seal(root/'manifest.json',m);Journal(root/'journal').write('prepared',event_key='prepared',proposal_slots=6)
    atomic_json(root/'progress.json',status(root));verify(root);return m


def verify(root):
    root=Path(root).resolve();m=api.unseal(root/'manifest.json')
    if m['version']!=VERSION or m['code_sha256']!=hashes():raise ValueError('code_integrity')
    if (m['generation_seed'],m['planning_seed'],m['proposal_slots'])!=(8,7,6):raise ValueError('contract_integrity')
    for p,d in m['inputs'].items():
        if frozen.sha(root/p)!=d:raise ValueError('input_integrity')
    for name,inventory in api.unseal(root/'source_inventories.json').items():
        if frozen.campaign.history.inventory(ROOT/name)!=inventory:raise ValueError('historical_source_changed')
    api.verify(root/'api')
    for path in (root/'slots').glob('*/result.json'):
        v=api.unseal(path);index=int(path.parent.name)
        if v['slot']!=index or v['API_result_sha256']!=frozen.sha(root/'api/B/result.json'):raise ValueError('result_binding')
        entry=api.unseal(root/'api/B/result.json')['batch_response']['slots'][index]
        if v['candidate_sha256']!=entry.get('candidate_sha256'):raise ValueError('candidate_binding')
        for name,digest in v.get('artifact_sha256',{}).items():
            if frozen.sha(root/name)!=digest:raise ValueError('physical_evidence_changed')
    log=root/'journal/progress.jsonl'
    if log.exists() and not (root/'journal/journal_pending.json').exists():
        _,_,last=Journal._prefix(None,log.read_bytes())
        if last!=api.read(root/'journal/status.json')['last_progress']:raise ValueError('journal_integrity')
    if (root/'report.json').exists():
        report=api.unseal(root/'report.json')
        if report!=status(root):raise ValueError('report_integrity')
    return m


def physical(root,index,entry):
    child=root/f'e{index}';candidate=entry['candidate'];(child/'candidates').mkdir(parents=True)
    path=child/'candidates/0000.json';atomic_json(path,candidate)
    cm={'schema':VERSION+'_cold','count':1,'planning_seed':7,'candidates':[{'index':0,'path':'candidates/0000.json','sha256':entry['candidate_sha256'],'file_sha256':frozen.sha(path)}],
        'validator':pilot.validator_contract(),'reachability_preflight':pilot.preflight_contract()}
    atomic_json(child/'manifest.json',cm);atomic_json(child/'results.json',{'schema':'case2_pilot_results_v1','rows':[],'sha256':smoke.context.fingerprint([])})
    atomic_json(child/'state.json',{'schema':'case2_pilot_state_v1','next_index':0,'consumed':0,'active':None,'finished':False})
    calls=0
    def native(c,cp,resume,j,stop):
        nonlocal calls
        if calls or resume or cp.exists() or c!=candidate:raise ValueError('one_cold_call_required')
        calls+=1
        api.seal(root/'slots'/str(index)/'native_started.json',{'candidate_sha256':entry['candidate_sha256'],'resume':False,'trajectory_reference':None})
        tick=time.perf_counter();out=pilot.native(c,cp,False,j,stop)
        api.seal(root/'slots'/str(index)/'native_receipt.json',{'native_wall_s':time.perf_counter()-tick})
        return out
    def verified(p):
        if Path(p).resolve()!=child:raise ValueError('wrong_child')
        if api.read(path)!=candidate or api.read(child/'manifest.json')!=json.loads(json.dumps(cm)):raise ValueError('child_input_changed')
        return api.read(child/'manifest.json')
    tick=time.perf_counter()
    with patch.object(pilot,'verified',verified):pilot.run(child,resume=False,evaluate=native,stop=lambda:(root/'CANCEL').exists())
    export_end=time.perf_counter();value=prior.extract(child)
    value.update(controller_wall_s=time.perf_counter()-tick,report_extraction_wall_s=time.perf_counter()-export_end)
    receipt=root/'slots'/str(index)/'native_receipt.json'
    if receipt.exists():value.update(api.unseal(receipt))
    return value


def status(root):
    root=Path(root);rows=[api.unseal(p) for p in sorted((root/'slots').glob('*/result.json'))]
    receipt=api.unseal(root/'api/B/result.json') if (root/'api/B/result.json').exists() else {}
    complete=[r for r in rows if r.get('complete_cycle_PASS') and r.get('J') is not None]
    return {'version':VERSION,'consumed':len(rows),'pending':[i for i in range(6) if i not in {r['slot'] for r in rows}],
        'physical_entries':sum((root/'slots'/str(i)/'native_started.json').exists() for i in range(6)),
        'logical_requests':int(bool(receipt)),'API_attempts':len(list((root/'api/B').glob('attempt_*_receipt.json'))),
        'API_attempt_wall_s':sum(api.unseal(p).get('wall_s',0) for p in (root/'api/B').glob('attempt_*_receipt.json')),
        'native_wall_s':sum(api.unseal(p).get('native_wall_s',0) for p in (root/'slots').glob('*/native_receipt.json')),
        'slot_controller_wall_s':sum(v.get('wall_new_slot_s',0) for v in rows),
        'model_entries_received':receipt.get('batch_response',{}).get('model_entries_received',0),
        'complete_cycles':len(complete),'best':min(complete,key=lambda x:x['J']) if complete else None,'rows':rows}


def run(root,*,technical=False,sender=None,evaluate=None,after_physical=None):
    root=Path(root).resolve();m=verify(root)
    if m['technical_fake_only']!=technical or technical!=(evaluate is not None):raise ValueError('fake_live_separation')
    if sender is None:
        if not (root/'api/B/result.json').exists() and 'GEMINI_API' not in os.environ:raise ValueError('credential_absent_no_calls')
        sender=lambda payload:api.sdk_call(payload,secret=os.environ['GEMINI_API'])
    with api.lock(root):
        journal=Journal(root/'journal');journal.recover()
        # A sealed result survives a crash between its publication and journal closure.
        keys={json.loads(line).get('event_key') for line in (root/'journal/progress.jsonl').read_text().splitlines()}
        for result in sorted((root/'slots').glob('*/result.json')):
            row=api.unseal(result);key=f"closed_{row['slot']}"
            if key not in keys:journal.write('slot_closed',event_key=key,slot=row['slot'],category=row['category'])
        if (root/'CANCEL').exists():return status(root)
        transport=api.run(root/'api',sender,technical=technical)
        if not (root/'api/B/result.json').exists():return {'transport':transport,**status(root)}
        receipt=api.unseal(root/'api/B/result.json');entries=receipt['batch_response']['slots'];seen={h:f'rcp/g0/s{i}' for i,h in enumerate(m['source_candidate_hashes'])}
        for i in range(6):
            entry=entries[i];h=entry.get('candidate_sha256');duplicate=seen.get(h) if h else None
            if h:seen.setdefault(h,f'rcp/g1/s{i}')
            directory=root/'slots'/str(i);result=directory/'result.json'
            if result.exists():continue
            if (root/'CANCEL').exists():break
            directory.mkdir(exist_ok=True);started=directory/'started.json';tick=time.perf_counter()
            if started.exists():value={'category':'infrastructure_error','reason':'unsealed_physical_start_not_repeated','M':None,'J':None}
            elif entry.get('gate',{}).get('admitted'):
                api.seal(started,{'candidate_sha256':h,'API_result_sha256':frozen.sha(root/'api/B/result.json'),'cold_start':True})
                journal.write('physical_start',event_key=f'start_{i}',slot=i,candidate_sha256=h)
                print(json.dumps({'event':'physical_start','slot':i,'duplicate_of':duplicate}),flush=True)
                try:
                    value=(evaluate or physical)(root,i,entry)
                except Exception as exc:
                    value={'category':'infrastructure_error','reason':'physical_exception','exception_type':type(exc).__name__,'M':None,'J':None}
                if after_physical:after_physical(i)
            else:value={'category':entry.get('category','invalid_response'),'reason':entry.get('reason'),'gate':entry.get('gate'),'M':None,'J':None}
            child=root/f'e{i}'
            value.update(slot=i,slot_id=f'rcp/g1/s{i}',candidate_sha256=h,duplicate_of=duplicate,
                physics_reexecuted=bool(duplicate and (directory/'native_started.json').exists()),physical_attempted=started.exists(),
                API_result_sha256=frozen.sha(root/'api/B/result.json'),HTTP_status=receipt.get('status'),wall_new_slot_s=time.perf_counter()-tick,
                artifact_sha256={str((child/p).relative_to(root)):d for p,d in frozen.campaign.history.inventory(child).items()} if child.exists() else {})
            if not value.get('complete_cycle_PASS'):value.update(M=None,J=None)
            api.seal(result,value);journal.write('slot_closed',event_key=f'closed_{i}',slot=i,category=value['category'])
            atomic_json(root/'progress.json',status(root));print(json.dumps({'slot':i,'consumed':status(root)['consumed'],'category':value['category']}),flush=True)
            if value['category']=='infrastructure_error' and started.exists():break
        current=status(root)
        if not current['pending'] and not (root/'report.json').exists():api.seal(root/'report.json',current)
        verify(root);return current


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','resume'));p.add_argument('--root',type=Path,required=True);p.add_argument('--execute',action='store_true');a=p.parse_args()
    if a.mode=='prepare':prepare(a.root);v=status(a.root)
    elif a.mode=='verify':verify(a.root);v=status(a.root)
    else:
        if not a.execute:p.error('--execute required')
        v=run(a.root)
    print(json.dumps({k:x for k,x in v.items() if k!='rows'},sort_keys=True))
