"""Four preregistered seed9 candidates, one cold native evaluation each; no Gemini."""
import argparse
import json
from pathlib import Path
import sys
import time
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import evaluate_rcp_v2_admitted_v1 as saved
import retry_rcp_distinct_seed9_v1 as source_retry
from journal_windows_v2 import Journal,atomic_json
api,pilot,frozen,smoke=saved.api,saved.pilot,saved.frozen,saved.smoke
VERSION='seed9_retry_admitted_four_cold_cycles_v1'
SOURCE=ROOT/'results/case2/diagnostic/rcp_v2_distinct_batch6_seed9_retry1_20261023'
SELECTED=(0,1,2,4)


def source_audit():
    source_retry.verify(SOURCE);report=api.unseal(SOURCE/'report.json');receipt=api.unseal(SOURCE/'api/B/result.json')
    if report['pending'] or report['slots_consumed']!=6 or receipt['status']!=200:raise ValueError('source_smoke_incomplete')
    text=receipt['response_outputs'][0]['text_redacted']
    if api.digest(text.encode())!=receipt['batch_response']['response_text_sha256']:raise ValueError('source_raw_hash')
    raw=smoke.batch.single.strict.json_value(text)['candidates'];actual=receipt['batch_response']['slots'];audit=[];selected=[]
    if len(raw)!=6 or len(actual)!=6:raise ValueError('six_original_entries_required')
    for i,entry in enumerate(actual):
        selector,candidate=smoke.batch.single.decode(json.dumps(raw[i]));gate=smoke.batch.single.existing.gate(selector)
        if smoke.batch.sha(raw[i])!=entry['entry_sha256'] or raw[i]!=entry['raw_entry'] or selector!=entry['selector'] or candidate!=entry['candidate'] or smoke.context.fingerprint(candidate)!=entry['candidate_sha256']:raise ValueError('source_raw_candidate_binding')
        if gate!=entry['gate']:raise ValueError('source_gate_changed')
        row=api.unseal(SOURCE/'slots'/str(i)/'result.json')
        if row!=report['rows'][i] or any(row.get(k)!=entry.get(k) for k in ('candidate_sha256','candidate','selector','gate','category')):raise ValueError('source_slot_binding')
        if gate['admitted']:selected.append(i)
        audit.append({'source_slot':i,'candidate_sha256':entry['candidate_sha256'],'candidate':candidate,'selector':selector,
          'raw_entry_sha256':entry['entry_sha256'],'category':entry['category'],'gate':gate,
          'slot_result_sha256':frozen.sha(SOURCE/'slots'/str(i)/'result.json')})
    if tuple(selected)!=SELECTED or len({r['candidate_sha256'] for r in audit})!=6:raise ValueError('admitted_set_disagrees_no_substitution')
    return audit


def hashes():
    return {**saved.hashes(),str(Path(__file__).relative_to(ROOT)):frozen.sha(Path(__file__)),
        str(Path(source_retry.__file__).relative_to(ROOT)):frozen.sha(Path(source_retry.__file__))}


def prepare(root,*,technical=False):
    root=Path(root).resolve()
    if root.exists():raise ValueError('fresh_root_required')
    frozen.campaign.legacy.common.base.check_branch();audit=source_audit()
    n5=frozen.unsealed(ROOT/'results/case2/n5/manifest.json');current=frozen.campaign.hashes()
    if smoke.context.fingerprint(n5['validator'])!=smoke.context.fingerprint(pilot.validator_contract()):raise ValueError('n5_validator_changed')
    if any(current.get(k)!=v for k,v in n5['code_sha256'].items()):raise ValueError('n5_code_changed')
    root.mkdir(parents=True);(root/'journal').mkdir();(root/'slots').mkdir()
    api.seal(root/'source_inventory.json',frozen.campaign.history.inventory(SOURCE));api.seal(root/'six_slot_audit.json',audit);records=[]
    for slot in SELECTED:
        candidate=audit[slot]['candidate'];child=root/f'e{slot}';(child/'candidates').mkdir(parents=True);p=child/'candidates/0000.json';atomic_json(p,candidate)
        cm={'schema':VERSION+'_single','count':1,'planning_seed':7,'candidates':[{'index':0,'path':'candidates/0000.json','sha256':audit[slot]['candidate_sha256'],'file_sha256':frozen.sha(p)}],
            'validator':pilot.validator_contract(),'reachability_preflight':pilot.preflight_contract()}
        atomic_json(child/'manifest.json',cm);atomic_json(child/'results.json',{'schema':'case2_pilot_results_v1','rows':[],'sha256':smoke.context.fingerprint([])})
        atomic_json(child/'state.json',{'schema':'case2_pilot_state_v1','next_index':0,'consumed':0,'active':None,'finished':False})
        records.append({'source_slot':slot,'candidate_sha256':audit[slot]['candidate_sha256'],'child':child.name,
            'manifest_sha256':frozen.sha(child/'manifest.json'),'candidate_file_sha256':frozen.sha(p)})
    m={'version':VERSION,'technical_fake_only':technical,'source_root':str(SOURCE),'source_manifest_sha256':frozen.sha(SOURCE/'manifest.json'),
       'source_receipt_sha256':frozen.sha(SOURCE/'api/B/result.json'),'source_report_sha256':frozen.sha(SOURCE/'report.json'),
       'source_inventory_sha256':frozen.sha(root/'source_inventory.json'),'six_slot_audit_sha256':frozen.sha(root/'six_slot_audit.json'),
       'selected_slots':list(SELECTED),'execution_order':list(SELECTED),'records':records,'code_sha256':hashes(),
       'planning_seed':7,'validator':pilot.validator_contract(),'preflight':pilot.preflight_contract(),
       'source_n5_manifest_sha256':frozen.sha(ROOT/'results/case2/n5/manifest.json'),'maximum_physical_allocations_s':7200,
       'initialization':'Fresh GeneralCycleSession per candidate; state/time zero; resume=False, trajectory_reference=None. No source checkpoint or trajectory copied.',
       'scope':'Four full cycles at most, original candidate allocation/order/parking. Production evaluator, physical policy and tolerances unchanged.',
       'one_shot':'One native call per selected candidate. Failure/timeout/crash consumes it, no replacement. Unsealed start becomes infrastructure_error, never implicitly rerun.',
       'stop':'After four selected candidates. Infrastructure error seals slot and halts current invocation; explicit resume may continue only remaining candidates.',
       'wall_limit':'120/600/1800 cooperative seconds per edge/task/candidate; 7200 seconds allocated search plus export/audit overhead, not a rigid two-hour wall cap.',
       'objective':{'M0':pilot.model.M0,'A0':pilot.model.A0,'weights':[.5,.5],'clamping':False},
       'M_A_J':'Parent scores only for verified complete native PASS. Native compact keeps original unscored layout-area metadata.',
       'Gemini_calls':0,'historical_results_imported':False}
    api.seal(root/'manifest.json',m);Journal(root/'journal').write('preregistered',event_key='prepared',source_slots=list(SELECTED))
    atomic_json(root/'progress.json',status(root));verify(root);return m


def verify(root):
    root=Path(root).resolve();m=api.unseal(root/'manifest.json')
    if m['version']!=VERSION or m['selected_slots']!=list(SELECTED) or m['code_sha256']!=hashes():raise ValueError('protocol_code_integrity')
    source_retry.verify(SOURCE)
    if frozen.sha(root/'source_inventory.json')!=m['source_inventory_sha256'] or frozen.campaign.history.inventory(SOURCE)!=api.unseal(root/'source_inventory.json'):raise ValueError('source_changed')
    if frozen.sha(root/'six_slot_audit.json')!=m['six_slot_audit_sha256']:raise ValueError('audit_integrity')
    if smoke.context.fingerprint(pilot.validator_contract())!=smoke.context.fingerprint(m['validator']):raise ValueError('validator_changed')
    for rec in m['records']:
        slot=rec['source_slot'];child=root/rec['child'];p=child/'candidates/0000.json';candidate=api.read(p)
        if frozen.sha(p)!=rec['candidate_file_sha256'] or frozen.sha(child/'manifest.json')!=rec['manifest_sha256'] or smoke.context.fingerprint(candidate)!=rec['candidate_sha256']:raise ValueError('child_input_integrity')
        if candidate!=api.unseal(SOURCE/'slots'/str(slot)/'result.json')['candidate']:raise ValueError('source_candidate_changed')
        path=root/'slots'/str(slot)/'result.json'
        if path.exists():
            v=api.unseal(path)
            if v['candidate_sha256']!=rec['candidate_sha256'] or v['source_slot']!=slot:raise ValueError('result_identity')
            for name,digest in v['artifact_sha256'].items():
                if frozen.sha(root/name)!=digest:raise ValueError('evaluation_evidence_changed')
    if (root/'report.json').exists() and api.unseal(root/'report.json')!=status(root):raise ValueError('final_report_binding')
    log=root/'journal/progress.jsonl'
    if log.exists() and not (root/'journal/journal_pending.json').exists():
        _,_,last=Journal._prefix(None,log.read_bytes())
        if last!=api.read(root/'journal/status.json')['last_progress']:raise ValueError('journal_integrity')
    return m


def status(root):
    root=Path(root);rows=[api.unseal(root/'slots'/str(i)/'result.json') for i in SELECTED if (root/'slots'/str(i)/'result.json').exists()]
    return {'version':VERSION,'consumed':len(rows),'pending':[i for i in SELECTED if i not in {r['source_slot'] for r in rows}],
        'physical_entries':sum((root/'slots'/str(i)/'native_started.json').exists() for i in SELECTED),
        'complete_cycles':sum(r.get('complete_cycle_PASS',False) for r in rows),'rows':rows,'Gemini_calls':0}


def run(root,*,technical=False,evaluate=None,after_native=None,after_seal=None):
    root=Path(root).resolve();m=verify(root)
    if m['technical_fake_only']!=technical or technical!=(evaluate is not None):raise ValueError('fake_live_separation')
    with api.lock(root):
        journal=Journal(root/'journal');journal.recover()
        keys={json.loads(line).get('event_key') for line in (root/'journal/progress.jsonl').read_text().splitlines()}
        for path in (root/'slots').glob('*/result.json'):
            row=api.unseal(path);key=f"closed_{row['source_slot']}"
            if key not in keys:journal.write('slot_closed',event_key=key,source_slot=row['source_slot'],category=row['category'])
        for rec in m['records']:
            slot=rec['source_slot'];directory=root/'slots'/str(slot);result=directory/'result.json';child=root/rec['child']
            if result.exists():continue
            if (root/'CANCEL').exists():break
            directory.mkdir(exist_ok=True);start=directory/'started.json'
            if start.exists():
                value={'category':'infrastructure_error','reason':'unsealed_evaluation_not_repeated','checkpoint':saved.last_checkpoint(child)}
            else:
                api.seal(start,{'candidate_sha256':rec['candidate_sha256'],'cold_start':True,'resume':False,'clock_start':0.0})
                journal.write('slot_start',event_key=f'start_{slot}',source_slot=slot);print(json.dumps({'event':'slot_start','source_slot':slot}),flush=True)
                calls=0
                def native(candidate,cp,resume,j,stop):
                    nonlocal calls
                    if calls or resume or cp.exists() or candidate!=api.read(child/'candidates/0000.json'):raise ValueError('one_cold_call_required')
                    calls+=1;api.seal(directory/'native_started.json',{'candidate_sha256':rec['candidate_sha256'],'resume':False,'trajectory_reference':None,'checkpoint_path':str(cp)})
                    tick=time.perf_counter();out=(evaluate or pilot.native)(candidate,cp,False,j,stop)
                    api.seal(directory/'native_receipt.json',{'native_wall_s':time.perf_counter()-tick,'calls':1})
                    if after_native:after_native(slot)
                    return out
                def verified(path):
                    if Path(path).resolve()!=child.resolve():raise ValueError('wrong_child')
                    verify(root);return api.read(child/'manifest.json')
                tick=time.perf_counter()
                try:
                    with patch.object(pilot,'verified',verified):pilot.run(child,resume=False,evaluate=native,stop=lambda:(root/'CANCEL').exists())
                    export_tick=time.perf_counter();value=saved.extract(child)
                    value['report_extraction_wall_s']=time.perf_counter()-export_tick
                except Exception as exc:
                    value={'category':'infrastructure_error','reason':'diagnostic_controller_exception','exception_type':type(exc).__name__,'checkpoint':saved.last_checkpoint(child)}
                value['controller_wall_s']=time.perf_counter()-tick
            if not value.get('complete_cycle_PASS'):value.update(M=None,A=None,J=None)
            if value.get('first_stop'):
                value['first_stop']['waypoint']=value['first_stop'].get('phase')
                if not value['first_stop']['waypoint']:value['first_stop']['missing_waypoint']='Not recorded in extracted stop; full immutable portfolio/query evidence retained.'
            value.update(source_slot=slot,candidate_sha256=rec['candidate_sha256'],terminal_for_this_protocol=True,
                artifact_sha256={str((child/name).relative_to(root)):digest for name,digest in frozen.campaign.history.inventory(child).items()})
            if (directory/'native_receipt.json').exists():value.update(api.unseal(directory/'native_receipt.json'))
            api.seal(result,value)
            if after_seal:after_seal(slot)
            journal.write('slot_closed',event_key=f'closed_{slot}',source_slot=slot,category=value['category'])
            atomic_json(root/'progress.json',status(root));print(json.dumps({'event':'slot_closed','source_slot':slot,'category':value['category'],'first_stop':value.get('first_stop'),'M':value.get('M'),'A':value.get('A'),'J':value.get('J')}),flush=True)
            if value['category']=='infrastructure_error' or (root/'CANCEL').exists():break
        result=status(root)
        if not result['pending'] and not (root/'report.json').exists():api.seal(root/'report.json',result)
        verify(root);return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','resume'));p.add_argument('--root',type=Path,required=True);p.add_argument('--execute',action='store_true');a=p.parse_args()
    if a.mode=='prepare':prepare(a.root);v=status(a.root)
    elif a.mode=='verify':verify(a.root);v=status(a.root)
    else:
        if not a.execute:p.error('--execute required')
        v=run(a.root)
    print(json.dumps({k:x for k,x in v.items() if k!='rows'},sort_keys=True))
