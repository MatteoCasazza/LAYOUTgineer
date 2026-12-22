"""Exactly one cold cycle for admitted RCP-v2 slots 0,1,4. No API or retry."""
import argparse
import copy
import json
from pathlib import Path
import sys
import time
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import smoke_rcp_v2_P1_ik_v1 as smoke
import n5_system_control_v1 as frozen
import pilot_v1 as pilot
from journal_windows_v2 import Journal,atomic_json
from stop_feedback_v2 import first_stop
from measured_feedback_report_v3 import first_collision,fixed
api=smoke.api
VERSION='case2_rcp_v2_admitted_three_cold_cycles_v1'
SOURCE=ROOT/'results/case2/diagnostic/rcp_v2_P1_ik_batch6_seed7_20261023'
SELECTED=(0,1,4)


def source_audit():
    smoke.verify(SOURCE);report=api.unseal(SOURCE/'report.json');rows=[];selected=[]
    if report['pending'] or report['slots_consumed']!=6:raise ValueError('source_smoke_incomplete')
    actual=api.unseal(SOURCE/'api/B/result.json')['batch_response']['slots']
    for row in report['rows']:
        basis=row['basis'];index=basis['index'];entry=actual[index]
        if basis['response_entry']!=entry:raise ValueError('source_slot_API_binding')
        candidate=entry.get('candidate');gate=None
        if candidate:
            decoded=smoke.batch.single.strict.decode(entry['selector'])
            if decoded!=candidate or smoke.context.fingerprint(candidate)!=basis['candidate_sha256']:raise ValueError('source_candidate_identity')
            gate=smoke.batch.single.existing.gate(entry['selector'])
            if gate!=entry['gate'] or gate['domain']!=basis['domain']:raise ValueError('source_gate_changed')
            if gate['admitted']:selected.append(index)
        rows.append({'source_slot':index,'candidate_sha256':basis['candidate_sha256'],'category':entry.get('category'),
             'gate':gate,'FK_qualified_P1_pre_grasp':row['IK'].get('FK_qualified'),'IK_trials':row['IK'].get('IK_trials'),
             'necessary_certificate':basis.get('necessary_certificate'),'slot_result_sha256':frozen.sha(SOURCE/'slots'/f'{index:03d}'/'result.json')})
    if tuple(selected)!=SELECTED:raise ValueError('admitted_set_disagrees_no_substitution')
    return rows,report


def hashes():
    values=frozen.campaign.hashes()
    for p in (Path(__file__),Path(smoke.__file__),Path(frozen.__file__)):
        values[str(p.relative_to(ROOT))]=frozen.sha(p)
    return values


def prepare(root,*,technical=False):
    root=Path(root).resolve()
    if root.exists():raise ValueError('fresh_root_required')
    frozen.campaign.legacy.common.base.check_branch();rows,source=source_audit()
    source_files=frozen.campaign.history.inventory(SOURCE)
    old=frozen.unsealed(ROOT/'results/case2/n5/manifest.json')
    if smoke.context.fingerprint(pilot.validator_contract())!=smoke.context.fingerprint(old['validator']):raise ValueError('n5_validator_changed')
    current_codes=frozen.campaign.hashes()
    if any(current_codes.get(k)!=v for k,v in old['code_sha256'].items()):raise ValueError('n5_code_changed')
    root.mkdir(parents=True);(root/'journal').mkdir();(root/'slots').mkdir();records=[]
    api.seal(root/'source_smoke_inventory.json',source_files);api.seal(root/'six_slot_gate_audit.json',rows)
    for slot in SELECTED:
        basis=source['rows'][slot]['basis'];candidate=basis['response_entry']['candidate'];child=root/f'evaluation_s{slot}'
        (child/'candidates').mkdir(parents=True);path=child/'candidates/0000.json';atomic_json(path,candidate)
        cm={'schema':VERSION+'_single_candidate','count':1,'planning_seed':7,
            'candidates':[{'index':0,'path':'candidates/0000.json','sha256':basis['candidate_sha256'],'file_sha256':frozen.sha(path)}],
            'validator':pilot.validator_contract(),'reachability_preflight':pilot.preflight_contract()}
        atomic_json(child/'manifest.json',cm);atomic_json(child/'results.json',{'schema':'case2_pilot_results_v1','rows':[],'sha256':smoke.context.fingerprint([])})
        atomic_json(child/'state.json',{'schema':'case2_pilot_state_v1','next_index':0,'consumed':0,'active':None,'finished':False})
        records.append({'source_slot':slot,'candidate_sha256':basis['candidate_sha256'],'child':child.name,
                        'manifest_sha256':frozen.sha(child/'manifest.json'),'candidate_file_sha256':frozen.sha(path)})
    m={'version':VERSION,'technical_fake_only':technical,'source_smoke':str(SOURCE),'source_manifest_sha256':frozen.sha(SOURCE/'manifest.json'),
       'source_inventory_sha256':frozen.sha(root/'source_smoke_inventory.json'),'six_slot_audit_sha256':frozen.sha(root/'six_slot_gate_audit.json'),
       'source_n5_manifest_sha256':frozen.sha(ROOT/'results/case2/n5/manifest.json'),'selected_slots':list(SELECTED),'records':records,
       'code_sha256':hashes(),'planning_seed':7,'validator':pilot.validator_contract(),'objective':{'M0':pilot.model.M0,'A0':pilot.model.A0,'weights':[.5,.5],'clamping':False},
       'initialization':'one fresh native cold start per source slot; no historical checkpoint/trajectory; trajectory_reference=None, resume=False',
       'one_shot':'Each slot has at most one native evaluation. Failure, timeout, cooperative interruption or crash is terminal for that slot; never retry or replace. Resume skips closed slots; uncertain open evaluation becomes infrastructure_error without rerun.',
       'scope':'full cycle with original allocation/order/parking and policy; compact reports, checkpoint v2 and terminal witnesses in each new child root',
       'execution_order':list(SELECTED),'maximum_physical_allocations_s':5400,'wall_cap':'native 120/600/1800 cooperative caps per candidate; export/audit overhead separate; not a rigid 90-minute deadline',
       'stop':'after three evaluations; infrastructure failure seals slot and stops current invocation, later explicit resume may continue remaining source slots',
       'Gemini_calls':0,'historical_results_imported':False,'M_J':'only native verified complete PASS qualifies; no partial-cycle score'}
    api.seal(root/'manifest.json',m);Journal(root/'journal').write('preregistered',event_key='prepared',slots=list(SELECTED),native_calls=0)
    verify(root);return m


def verify(root):
    root=Path(root).resolve();m=api.unseal(root/'manifest.json')
    if m['version']!=VERSION or m['selected_slots']!=list(SELECTED) or m['code_sha256']!=hashes():raise ValueError('protocol_code_integrity')
    smoke.verify(SOURCE)
    if frozen.sha(root/'source_smoke_inventory.json')!=m['source_inventory_sha256'] or frozen.sha(root/'six_slot_gate_audit.json')!=m['six_slot_audit_sha256']:raise ValueError('source_inventory_binding')
    if frozen.campaign.history.inventory(SOURCE)!=api.unseal(root/'source_smoke_inventory.json'):raise ValueError('source_smoke_changed')
    if smoke.context.fingerprint(pilot.validator_contract())!=smoke.context.fingerprint(m['validator']):raise ValueError('validator_contract_changed')
    for rec in m['records']:
        child=root/rec['child'];cm=api.read(child/'manifest.json');candidate=api.read(child/'candidates/0000.json')
        if frozen.sha(child/'manifest.json')!=rec['manifest_sha256'] or frozen.sha(child/'candidates/0000.json')!=rec['candidate_file_sha256'] or smoke.context.fingerprint(candidate)!=rec['candidate_sha256']:raise ValueError('child_input_integrity')
        source=api.unseal(SOURCE/'slots'/f"{rec['source_slot']:03d}"/'result.json')['basis']['response_entry']['candidate']
        if candidate!=source or cm['count']!=1 or cm['planning_seed']!=7:raise ValueError('candidate_changed_or_replaced')
        directory=root/'slots'/str(rec['source_slot']);result=directory/'result.json'
        if result.exists():
            value=api.unseal(result)
            if value['candidate_sha256']!=rec['candidate_sha256']:raise ValueError('result_candidate_binding')
            for path,digest in value['artifact_sha256'].items():
                if frozen.sha(root/path)!=digest:raise ValueError('evaluation_evidence_changed')
    log=root/'journal/progress.jsonl'
    if log.exists() and not (root/'journal/journal_pending.json').exists():
        unused,unused,last=Journal._prefix(None,log.read_bytes())
        if last!=api.read(root/'journal/status.json')['last_progress']:raise ValueError('journal_integrity')
    return m


def last_checkpoint(child):
    paths=sorted(child.glob('0000_*/checkpoint_v2/manifest.json'))
    if not paths:return None
    path=paths[-1];envelope=api.read(path);payload=envelope['payload']
    candidate=api.read(child/'candidates/0000.json')
    pilot.store.read(path,payload['identity'],candidate['schedule']['actions'])
    return {'path':str(path),'sha256':frozen.sha(path),
      **{key:payload[key] for key in ('completed_action_ids','next_action_index','state','consumed')}}


def extract(child):
    compacts=sorted(child.glob('0000_*/compact_*.json'))
    if not compacts:
        abandoned=next(child.glob('0000_*/abandoned.json'),None)
        return {'category':'infrastructure_error','first_stop':None,'native_error':api.read(abandoned) if abandoned else None,'checkpoint':last_checkpoint(child),'M':None,'J':None}
    path=compacts[-1];bundle=frozen.summarize_bundle(path);meta=bundle['metadata'];stop=first_stop(path)
    if meta.get('evaluation_status')=='pass':stop=None
    elif stop and not stop.get('phase'):
        audits=[a for a in bundle['audits'] if a.get('task')==stop.get('task') and a.get('accepted')==0]
        if audits:stop.update(phase=audits[-1]['stage'],phase_source='joint_target_generation')
    witness=bundle['first_global_collision']
    if witness:
        digest=witness['evidence_object_sha256'];payload=api.read(path)['payload'];cp=payload.get('checkpoint')
        obj=path.parent/cp['objects']/(digest+'.json') if cp and any(x['sha256']==digest for x in cp['envelope']['payload']['evidence']) else path.parent/'objects'/(digest+'.json')
        data=api.read(obj);queries=data.get('runtime_evidence',{}).get('queries',[]) if 'runtime_evidence'in data else data.get('rows',[])
        raw=first_collision(queries,digest)
        if raw:witness=fixed.measured_collision(raw,'rejected_branch_not_whole_layout')
    checkpoint=path.parent/'checkpoint_v2/manifest.json';cp=None
    if checkpoint.exists():
        cp={'path':str(checkpoint),'sha256':frozen.sha(checkpoint),**bundle['checkpoint']}
        if api.read(path)['payload']['checkpoint']['envelope']!=api.read(checkpoint):raise ValueError('checkpoint_export_disagreement')
    summary=api.read(sorted(path.parent.glob('summary_*.json'))[-1]);complete=summary.get('J') is not None and meta.get('evaluation_status')=='pass'
    reasons=meta.get('failure_reasons',[]);timed=any(t in str(reasons).lower() for t in ('wall_time','timeout','time_guard','temporal_guard'))
    category='feasible' if complete else 'time_guard_inconclusive' if timed else 'search_inconclusive' if meta.get('evaluation_status') in ('path_search_exhausted','incomplete','execution_interrupted','timeout') else summary['outcome']
    completed=(bundle.get('checkpoint') or {}).get('completed_action_ids',[])
    return {'category':category,'evaluation_status':meta.get('evaluation_status'),'native_outcome':summary['outcome'],
        'first_stop':stop,'task_reached':(stop or {}).get('task') or (stop or {}).get('action') or (completed[-1] if completed else None),
        'completed_action_ids':completed,'failure_reasons':reasons,'collision_samples_by_task':bundle['collisions_by_task'],
        'first_measured_collision':witness,'collision_scope':'measured rejected sample is not an impossibility proof for the whole layout',
        'computation':meta.get('computation'),'edge_costs':meta.get('edge_costs'),'action_costs':bundle['actions'],'budget_stops':meta.get('budget_stops'),
        'checkpoint':cp,'last_state':meta.get('state'),'A':summary.get('area'),'M':summary.get('makespan_s') if complete else None,'J':summary.get('J') if complete else None,
        'evaluation_export_wall_s':summary.get('wall_s'),'compact_sha256':frozen.sha(path),'compact_path':str(path),'complete_cycle_PASS':complete}


def status(root):
    root=Path(root);rows=[api.unseal(root/'slots'/str(slot)/'result.json') for slot in SELECTED if (root/'slots'/str(slot)/'result.json').exists()]
    return {'version':VERSION,'consumed':len(rows),'pending':[slot for slot in SELECTED if slot not in {r['source_slot'] for r in rows}],
      'complete_cycles':sum(r.get('complete_cycle_PASS',False) for r in rows),'rows':rows,'Gemini_calls':0}


def run(root,*,technical=False,evaluate=None,after_native=None):
    root=Path(root).resolve();m=verify(root)
    if m['technical_fake_only']!=technical or technical!=(evaluate is not None):raise ValueError('fake_live_separation')
    with api.lock(root):
        journal=Journal(root/'journal');journal.recover()
        for rec in m['records']:
            slot=rec['source_slot'];directory=root/'slots'/str(slot);result_path=directory/'result.json'
            if result_path.exists():continue
            if (root/'CANCEL').exists():break
            child=root/rec['child'];start=directory/'started.json';directory.mkdir(exist_ok=True)
            if start.exists():
                value={'category':'infrastructure_error','reason':'unsealed_evaluation_not_repeated','checkpoint':last_checkpoint(child),'M':None,'J':None}
            else:
                api.seal(start,{'candidate_sha256':rec['candidate_sha256'],'resume':False,'clock_start':0.0})
                journal.write('slot_start',event_key=f'start_{slot}',source_slot=slot,candidate_sha256=rec['candidate_sha256'])
                print(json.dumps({'event':'slot_start','source_slot':slot}),flush=True)
                calls=0
                def native(candidate,cp,resume,j,stop):
                    nonlocal calls
                    if calls or resume or cp.exists() or candidate!=api.read(child/'candidates/0000.json'):raise ValueError('one_cold_call_required')
                    calls+=1;api.seal(directory/'native_started.json',{'checkpoint_path':str(cp),'resume':False,'trajectory_reference':None,'candidate_sha256':rec['candidate_sha256']})
                    tick=time.perf_counter();out=(evaluate or pilot.native)(candidate,cp,False,j,stop)
                    api.seal(directory/'native_receipt.json',{'wall_s':time.perf_counter()-tick,'calls':1})
                    if after_native:after_native(slot)
                    return out
                def verified(path):
                    if Path(path).resolve()!=child.resolve():raise ValueError('wrong_child')
                    verify(root);return api.read(child/'manifest.json')
                tick=time.perf_counter()
                with patch.object(pilot,'verified',verified):pilot.run(child,resume=False,evaluate=native,stop=lambda:(root/'CANCEL').exists())
                report_tick=time.perf_counter();value=extract(child)
                value.update(controller_wall_s=time.perf_counter()-tick,report_extraction_wall_s=time.perf_counter()-report_tick)
            # Incomplete/interrupted child is terminal here, regardless of pilot's resumable state.
            value.update(source_slot=slot,candidate_sha256=rec['candidate_sha256'],terminal_for_this_protocol=True,
                         artifact_sha256={str((child/path).relative_to(root)):digest for path,digest in frozen.campaign.history.inventory(child).items()})
            if (directory/'native_receipt.json').exists():value['native_wall_s']=api.unseal(directory/'native_receipt.json')['wall_s']
            api.seal(result_path,value);journal.write('slot_closed',event_key=f'closed_{slot}',source_slot=slot,category=value['category'])
            print(json.dumps({'event':'slot_closed','source_slot':slot,'category':value['category'],'M':value.get('M'),'J':value.get('J')}),flush=True)
            atomic_json(root/'progress.json',status(root))
            if value['category']=='infrastructure_error' or (root/'CANCEL').exists():break
        value=status(root)
        if not value['pending'] and not (root/'report.json').exists():api.seal(root/'report.json',value)
        verify(root);return value


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','resume'));p.add_argument('--root',type=Path,required=True);p.add_argument('--execute',action='store_true');a=p.parse_args()
    if a.mode=='prepare':v=prepare(a.root)
    elif a.mode=='verify':verify(a.root);v=status(a.root)
    else:
        if not a.execute:p.error('--execute required')
        v=run(a.root)
    print(json.dumps({k:v for k,v in v.items() if k not in ('rows','code_sha256')},sort_keys=True))
