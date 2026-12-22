"""One new Base-only technical batch, frozen SDK payload; never evaluate physics."""
from thesis.proposers.rcp_resources import source_reference_hash
import sys,json,copy,math,time,argparse,base64,csv
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_ga_smoke_v1 as prior
old=prior.old;read=prior.read;sha=prior.sha;unseal=prior.unseal;put=prior.put
VERSION='wg1_Base_infrastructure_retry_v1';SOURCE=ROOT/'results/case2/wg1';BASE_PATHS=tuple(prior.hashes())


def hashes():return {p:source_reference_hash(p,ROOT,sha) for p in list(BASE_PATHS)+[Path(__file__).relative_to(ROOT).as_posix()]}

def snapshot():return prior.previous.frozen.inventory(SOURCE)


def differences(a,b,path=''):
    if type(a)!=type(b):return [dict(path=path,before=a,after=b)]
    if isinstance(a,dict):return [dict(path=path+'/'+k,before=a.get(k),after=b.get(k)) for k in a.keys()^b.keys()]+[r for k in sorted(a.keys()&b.keys()) for r in differences(a[k],b[k],path+'/'+k)]
    if isinstance(a,list):return [r for i,(x,y) in enumerate(zip(a,b)) for r in differences(x,y,path+'/'+str(i))]
    return [] if a==b else [dict(path=path,before=a,after=b)]


def source_audit(*,deep=True):
    if deep:prior.verify(SOURCE)
    d=SOURCE/'base/generation_000';attempts=[];eligible=True;uncertain=[];payloads=[];pins={}
    intents=sorted(d.glob('attempt_*_intent.json'))
    if len(intents)!=5:raise ValueError('expected_five_source_attempts')
    for p in intents:
        stem=p.name.replace('_intent.json','');error=d/(stem+'_error.json');response=d/(stem+'_response.json');payload=d/(stem+'_payload.json')
        intent=read(p);assert sha(payload)==intent['request']['SDK_payload_sha256']
        confirmed=error.exists() and not response.exists();value=read(error) if error.exists() else {};status=(value.get('error') or {}).get('status_code');kind=(value.get('error') or {}).get('type')
        service=confirmed and type(status) is int and 500<=status<600 and kind=='ServerError'
        if not confirmed or type(status) is not int:uncertain.append(stem)
        eligible=eligible and service;payloads.append(read(payload))
        for f in (p,error,payload):
            if f.exists():pins[str(f)]=sha(f)
        attempts.append(dict(attempt=intent['attempt'],HTTP_status=status,error_type=kind,confirmed_service_error=service,uncertain=not confirmed,wall_s=value.get('wall_s'),payload_sha256=sha(payload),intent_sha256=sha(p),error_receipt_sha256=sha(error) if error.exists() else None))
    for p in (d/'api.json',d/'batch_accounting_v3.json',SOURCE/'manifest.json'):
        pins[str(p)]=sha(p)
    if read(d/'api.json')['outcome']!='infrastructure_error':raise ValueError('source_not_sealed_infrastructure_error')
    for i in range(6):
        p=SOURCE/'base/slots'/f's{i:02d}'/'summary.json';r=unseal(p)
        if r['category']!='infrastructure_error' or r['genotype'] is not None:raise ValueError('source_Base_slot_not_closed_without_selector')
        pins[str(p)]=sha(p)
    origin=unseal(SOURCE/'origin.json');inc=origin['VLM']['rcp']['incumbent'];refpath=prior.SOURCE/'rcp'/f'generation_{inc["generation"]:03d}'/f'proposal_{inc["index"]:03d}'/'constructive_decode.json';reference=unseal(refpath);pins[str(refpath)]=sha(refpath);locals=[]
    for i in range(3):
        p=SOURCE/'rcp/slots'/f's{i:02d}';r=unseal(p/'summary.json');dec=unseal(p/'constructive_decode.json');s=r['locality']['pose_metrics']['sources'];maximum=max(x['dXY_m'] for x in s)
        if not math.isclose(maximum,r['locality']['pose_metrics']['XY_max_m'],rel_tol=0,abs_tol=1e-12):raise ValueError('locality_summary_mismatch')
        name=max(s,key=lambda x:x['dXY_m'])['resource'] if maximum>0 else None;before=next(x for x in reference['trace'] if x['resource']==name) if name else None;after=next(x for x in dec['trace'] if x['resource']==name) if name else None
        row=dict(slot=i,max_world_XY_m=maximum,source=name,local_target_met=r['locality']['local_target_met'],reference=inc['slot_id'],candidate_sha256=r['candidate_sha256'],piece_before=before['selection']['piece'] if before else None,piece_after=after['selection']['piece'] if after else None,component_before=before['selection']['component'] if before else None,component_after=after['selection']['component'] if after else None,
            polygon_cell_before=before['free_region']['pieces'][before['selection']['piece']]['polygon_cell'] if before else None,polygon_cell_after=after['free_region']['pieces'][after['selection']['piece']]['polygon_cell'] if after else None,
            same_free_region=old.legacy.fingerprint(before['free_region'])==old.legacy.fingerprint(after['free_region']) if before else None,
            index_change_is_not_persistent_identity='Different free region: indices are not persistent cells/components',admitted=r['admitted'])
        row['piece_index_changed']=row['piece_before']!=row['piece_after'] if name else False
        row['all_poses_unchanged']=all(x['dXY_m']==0 and x['dyaw_rad']==0 for x in s)
        locals.append(row)
        for f in (p/'summary.json',p/'constructive_decode.json'):pins[str(f)]=sha(f)
    diff=[dict(attempt=i,changes=differences(payloads[0],p)) for i,p in enumerate(payloads)]
    # Source operation uncertainty: no unresolved API intent, no unsealed controller invocation.
    unfinished=[str(p.parent) for p in (SOURCE/'invocations').glob('*/start.json') if not p.with_name('finish.json').exists()]
    return dict(integrity='PASS',source_manifest_sha256=sha(SOURCE/'manifest.json'),attempts=attempts,uncertain_API_attempts=uncertain,unfinished_controller_invocations=unfinished,eligible=eligible and not uncertain and not unfinished,
        Base_slots_sealed=6,old_response_selectors=0,source_pins=pins,source_API_wall_s=read(d/'api.json')['wall_s'],payload_differences_from_attempt0=diff,reference_attempt=0,reference_payload_sha256=sha(d/'attempt_000_payload.json'),payload_scope=payloads[0]['scope'],RCP_local_slots=locals)


class FrozenCapturedClient(old.legacy.common.CapturedClient):
    def generate_content(self,**kwargs):
        from google.genai import types
        payload_path=self.directory.parent.parent/'frozen_request.json';p=read(payload_path)
        parts=[]
        for part in p['contents']:
            if 'text' in part:parts.append(part['text'])
            else:
                blob=part['inline_data'];parts.append(types.Part.from_bytes(data=base64.b64decode(blob['data_base64']),mime_type=blob['mime_type']))
        frozen=dict(model=p['model'],contents=parts,config=types.GenerateContentConfig(**copy.deepcopy(p['config'])))
        if old.legacy.common.sdk_payload(frozen)!=p:raise ValueError('frozen_SDK_payload_mismatch_no_send')
        # Super records the exact restored kwargs before delegating; never forward
        # the adapter's schema object which SDK normalization may have mutated.
        return super().generate_content(**frozen)


@contextmanager
def bound(root):
    with prior.bound(root,'base'),patch.object(old.engine,'code_hashes',hashes),patch.object(old.legacy,'code_hashes',hashes),patch.object(old.engine.v2,'RecordingClient',FrozenCapturedClient):yield


def prepare(root,*,technical=False):
    root=Path(root).resolve()
    if root.exists():raise ValueError('fresh_Base_only_retry_root_required')
    audit=source_audit()
    if not audit['eligible']:raise ValueError('source_retry_not_authorized_by_receipts')
    inventory=snapshot();root.mkdir(parents=True);(root/'context').mkdir();(root/'journal').mkdir()
    put(root/'source_audit.json',audit);put(root/'source_inventory.json',inventory)
    original=unseal(SOURCE/'origin.json');put(root/'origin.json',dict(VLM=dict(base=original['VLM']['base'])))
    for name in ('base_prompt.txt','base_feedback.json'):(root/'context'/name).write_bytes((SOURCE/'context'/name).read_bytes())
    (root/'frozen_request.json').write_bytes((SOURCE/'base/generation_000/attempt_000_payload.json').read_bytes())
    with bound(root):child=old.engine.prepare(root/'base',SOURCE/'base/context/scene.png',SOURCE/'base/context/manifest.json',batch_size=6,generations=1,seed=111)
    d=root/'base/generation_000';d.mkdir()
    for name in ('prompt.txt','feedback.json'):(d/name).write_bytes((SOURCE/'base/generation_000'/name).read_bytes())
    ctx=read(SOURCE/'base/generation_000/manifest.json');ctx['parent_manifest_sha256']=sha(root/'base/manifest.json');old.legacy.save(d/'manifest.json',ctx)
    m=dict(schema=VERSION,technical_fake_only=technical,source_root=str(SOURCE),source_manifest_sha256=audit['source_manifest_sha256'],source_audit_sha256=sha(root/'source_audit.json'),source_inventory_sha256=sha(root/'source_inventory.json'),origin_sha256=sha(root/'origin.json'),frozen_request_sha256=sha(root/'frozen_request.json'),child_manifest_sha256=sha(root/'base/manifest.json'),generation_context_sha256=sha(d/'manifest.json'),code_sha256=hashes(),planned_slots=6,old_closed_reservations=6,source_transport_attempts=5,max_new_logical_batches=1,max_new_transport_attempts=5,
        same='Byte-identical adapter SDK payload to original attempt000 on every new transport attempt. Prompt/PNG/schema/model/temperature/seed111 unchanged; HTTP/server180s, SDK retries1. HTTP wire bytes were not recorded and are not claimed.',
        differences='Original attempts had schema property_ordering/propertyOrdering mutations. Original artifacts untouched. Reference000 frozen explicitly; deep reconstruction before every call prevents drift.',
        retry='Same bounded adapter: max5 confirmed transient HTTP attempts, backoffs15/30/60/120; no HTTP400 retry, no unknown delivery resend, no second logical batch or replacement.',
        max_physical_evaluations=0,physical_budget_reference_s=[120,600,1800],planning_seed=7,model_settings=child['model_settings'],image_sha256=child['image_sha256'],schema_sha256=child['response_schema_sha256'],catalog_sha256=child['catalog_sha256'],wall_limit_s=3600,transport_backoff_allowance_s=1125,
        scoring='All new M/A/J null, technical decoding/gates/locality only. Original six infrastructure slots remain closed. Historical costs and new costs separate.',RCP_and_GA_execution=False)
    put(root/'manifest.json',m);(root/'manifest.sha256').write_text(sha(root/'manifest.json')+'\n');verify(root);return publish(root)


def verify(root):
    root=Path(root);m=unseal(root/'manifest.json')
    if sha(root/'manifest.json')!=(root/'manifest.sha256').read_text().strip() or m['schema']!=VERSION or m['code_sha256']!=hashes():raise ValueError('retry_manifest_code_integrity')
    for name,key in (('source_audit.json','source_audit_sha256'),('source_inventory.json','source_inventory_sha256'),('origin.json','origin_sha256'),('frozen_request.json','frozen_request_sha256')):
        if sha(root/name)!=m[key]:raise ValueError('retry_provenance_changed')
    if snapshot()!=unseal(root/'source_inventory.json'):raise ValueError('wg1_changed')
    if sha(SOURCE/'manifest.json')!=m['source_manifest_sha256']:raise ValueError('source_manifest_changed')
    for p,h in unseal(root/'source_audit.json')['source_pins'].items():
        if sha(Path(p))!=h:raise ValueError('source_receipt_changed')
    if (root/'rcp').exists() or (root/'ga').exists():raise ValueError('Base_only_retry')
    child=root/'base';d=child/'generation_000'
    if sha(child/'manifest.json')!=m['child_manifest_sha256'] or sha(d/'manifest.json')!=m['generation_context_sha256']:raise ValueError('child_manifest_changed')
    with bound(root):old.engine.verified(child)
    for name in ('prompt.txt','feedback.json'):
        if (d/name).read_bytes()!=(SOURCE/'base/generation_000'/name).read_bytes():raise ValueError('payload_context_changed')
    for p in d.glob('attempt_*_intent.json'):
        h=read(p)['request'].get('SDK_payload_sha256');payload=p.with_name(p.name.replace('_intent.json','_payload.json'))
        if h and (sha(payload)!=h or h!=m['frozen_request_sha256']):raise ValueError('retry_payload_drift')
    if (d/'api.json').exists():
        api=read(d/'api.json')
        if api.get('response') and sha(d/api['response'])!=api['response_sha256']:raise ValueError('retry_response_changed')
        if unseal(d/'batch_accounting_v3.json')['API_receipt_sha256']!=sha(d/'api.json'):raise ValueError('retry_API_ledger_changed')
    for p in (child/'slots').glob('*/summary.json'):
        row=unseal(p)
        if row['physics_executed'] or any(row[k] is not None for k in ('M','A','J')):raise ValueError('retry_physics_forbidden')
        for relative,h in row['artifacts'].items():
            if sha(p.parent/relative)!=h:raise ValueError('retry_slot_integrity')
    for p in root.rglob('progress.jsonl'):
        if p.with_name('journal_pending.json').exists():raise ValueError('explicit_journal_recovery_required')
        _,_,last=old.engine.Journal._prefix(None,p.read_bytes())
        if last!=read(p.with_name('status.json'))['last_progress']:raise ValueError('retry_journal_integrity')
    log=root/'journal/progress.jsonl'
    if log.exists():
        for line in log.read_bytes().splitlines():
            e=json.loads(line)
            if e['kind']=='slot_sealed':
                if sha(root/'base/slots'/('s'+str(e['slot']).zfill(2))/'summary.json')!=e['summary_sha256']:raise ValueError('retry_slot_event_binding')
            elif e['kind']=='batch_received':
                if sha(d/'api.json')!=e['receipt_sha256'] or sha(d/'batch_accounting_v3.json')!=e['ledger_sha256']:raise ValueError('retry_batch_event_binding')
    return m


def publish(root):
    root=Path(root);d=root/'base/generation_000';rows=[unseal(p) for p in sorted((root/'base/slots').glob('*/summary.json'))];api=old.engine.api_accounting(root/'base')
    consumed=6 if (d/'api.json').exists() or list(d.glob('attempt_*_intent.json')) else 0
    starts=list((root/'invocations').glob('*/start.json'));unknown=[str(p.parent) for p in starts if not p.with_name('finish.json').exists()];wall=sum(unseal(p.with_name('finish.json'))['wall_s'] for p in starts if p.with_name('finish.json').exists())
    state=dict(schema=VERSION,planned=6,consumed=consumed,sealed=len(rows),pending=consumed-len(rows),API=api,wall_s=wall,source_API_wall_s=unseal(root/'source_audit.json')['source_API_wall_s'],unclosed_invocations=unknown,halt=unseal(root/'halt.json') if (root/'halt.json').exists() else None,physics=0,best_J=None,rows=rows,old_closed_slots=6,overflow_consumed=len(unseal(d/'overflow.json')['extra_entries']) if (d/'overflow.json').exists() else 0)
    old.legacy.atomic_json(root/'progress.json',dict(payload=state,sha256=old.legacy.fingerprint(state)));return state


def resume(root,*,execute=False,client=None,sleep_fn=time.sleep,fault=None,clock=time.perf_counter):
    root=Path(root);started=clock();m=unseal(root/'manifest.json')
    if not execute or m['technical_fake_only']!=(client is not None):raise ValueError('explicit_execute_and_client_mode_required')
    manager=root/'manager';manager.mkdir(exist_ok=True)
    with old.engine.Journal(manager)._writer(),prior.previous.frozen.integrity_cache():
        for p in root.rglob('journal_pending.json'):old.engine.Journal(p.parent).recover()
        verify(root);state=publish(root)
        if state['sealed']==6 or state['halt']:return state
        if state['unclosed_invocations']:
            put(root/'halt.json',dict(reason='uncertain_operation_no_automatic_resend'));return publish(root)
        inv=root/'invocations'/str(time.time_ns());inv.mkdir(parents=True);put(inv/'start.json',dict(started_unix_s=time.time()))
        def available():return state['wall_s']+clock()-started<m['wall_limit_s']
        try:
            if not available():return None
            d=root/'base/generation_000'
            with bound(root):batch=old.engine.generate(root/'base',d,read(d/'manifest.json'),read(root/'base/manifest.json'),client,sleep_fn)
            old.legacy.emit(root,'Base_retry_batch','batch_received',receipt_sha256=sha(d/'api.json'),ledger_sha256=sha(d/'batch_accounting_v3.json'))
            if fault:fault('after_response')
            if batch['ledger'].get('extra_entries'):put(d/'overflow.json',dict(extra_entries=batch['ledger']['extra_entries'],physics_executed=False))
            (root/'base/slots').mkdir(exist_ok=True);origin=unseal(root/'origin.json')
            for i in range(6):
                output=root/'base/slots'/f's{i:02d}';output.mkdir(exist_ok=True)
                if not (output/'summary.json').exists():
                    if not available():return None
                    with bound(root):upstream,record=old.constructive_proposal(d,i,batch)
                    for p in upstream.glob('*.json'):
                        dest=output/p.name
                        if not dest.exists():dest.write_bytes(p.read_bytes())
                        elif dest.read_bytes()!=p.read_bytes():raise ValueError('retry_copy_changed')
                    if fault:fault('after_decode')
                    prior.seal_slot(root,'base',i,record,output,origin)
                    if fault:fault('after_summary')
                old.legacy.emit(root,'retry_slot'+str(i),'slot_sealed',slot=i,summary_sha256=sha(output/'summary.json'))
                print(json.dumps(dict(slot=i,category=unseal(output/'summary.json')['category'],physics=False)),flush=True)
        finally:put(inv/'finish.json',dict(wall_s=clock()-started));publish(root)
    return publish(root)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','resume'));p.add_argument('--root',type=Path,default=ROOT/'results/case2/wg1b1');p.add_argument('--execute',action='store_true');a=p.parse_args()
    with prior.previous.frozen.integrity_cache():
        if a.mode=='prepare':value=prepare(a.root)
        elif a.mode=='verify':verify(a.root);value=dict(integrity='PASS')
        elif a.mode=='status':verify(a.root);value=publish(a.root)
        else:value=resume(a.root,execute=a.execute) or unseal(a.root/'progress.json')
    if 'rows' in value:value={k:v for k,v in value.items() if k!='rows'}
    print(json.dumps(value,indent=2))

if __name__=='__main__':main()
