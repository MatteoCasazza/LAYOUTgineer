"""Final3 common reduced batch campaign. Frozen first-generation technical gate."""
import argparse
import base64
from contextlib import contextmanager
import json
from pathlib import Path
import sys
import time
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import final_campaign_v1 as base
import vlm_loop_v1 as engine
from thesis.experiments import final3_protocol as model
_original_generate=engine.generate
read,sha,fingerprint,atomic_json=base.read,base.sha,base.fingerprint,base.atomic_json
_original_proposal=engine.proposal
_original_evaluate=engine.evaluate_slot
_original_recording=engine.v2.RecordingClient


def save(path,value):
    engine.v2.save_artifact(path,value)


def sdk_payload(kwargs):
    """Exact adapter-boundary values, never auth/client/options/headers."""
    if set(kwargs)!={'model','contents','config'}:raise ValueError('unexpected_payload_keys')
    contents=kwargs['contents']
    parts=[]
    for item in contents if isinstance(contents,list) else [contents]:
        if isinstance(item,str):parts.append({'text':item})
        elif getattr(item,'inline_data',None):
            blob=item.inline_data
            parts.append({'inline_data':{'mime_type':blob.mime_type,'data_base64':base64.b64encode(blob.data).decode('ascii')}})
        else:raise ValueError('unsupported_payload_part')
    config=kwargs['config'].model_dump(mode='json',exclude_none=True,by_alias=True)
    return {'model':kwargs['model'],'contents':parts,'config':config,
        'scope':'actual adapter SDK call arguments; authentication excluded; not a claimed HTTP wire capture'}


class CapturedClient(_original_recording):
    def generate_content(self,**kwargs):
        index=len(list(self.directory.glob('attempt_*_intent.json')))
        path=self.directory/f'attempt_{index:03d}_payload.json'
        save(path,sdk_payload(kwargs))
        self.request={**self.request,'SDK_payload_sha256':sha(path)}
        return super().generate_content(**kwargs)


def code_hashes():
    values=base.code_hashes()
    for path in (Path(__file__),Path(model.__file__),Path(model.previous.__file__),Path(model.reduced.__file__),Path(model.reduced.single.__file__)):
        values[path.relative_to(ROOT).as_posix()]=sha(path)
    return values


@contextmanager
def bound(method,arm):
    protocol=model.Protocol(method,lambda row:extract_feedback(arm,row))
    with patch.object(engine,'model',protocol),patch.object(engine,'code_hashes',code_hashes),patch.object(engine.v2,'RecordingClient',CapturedClient),patch.object(engine,'generate',generate_batch):
        yield protocol


def prepare(root,*,technical=False,raw_cap=1000,generations=5):
    base.check_branch();root=Path(root).resolve()
    if root.exists():raise ValueError('fresh_final3_root_required')
    if type(raw_cap) is not int or raw_cap<1:raise ValueError('finite_raw_cap')
    if not technical and (raw_cap!=1000 or generations!=5):raise ValueError('frozen_campaign_size')
    root.mkdir(parents=True);arms={}
    for method in model.METHODS:
        with bound(method,root/method) as protocol:
            arm=engine.prepare(root/method,base.IMAGE/'scene.png',base.IMAGE/'manifest.json',batch_size=6,generations=generations,seed=7)
            prompt=protocol.prompt(read(root/method/'context/manifest.json'),6,0,None)
            (root/method/'initial_prompt.txt').write_bytes(prompt.encode())
        arms[method]={'preflight_only':False,'slots':6*generations,'batch_size':6,'generations':generations,'manifest_sha256':sha(root/method/'manifest.json'),'initial_prompt_sha256':sha(root/method/'initial_prompt.txt')}
    m={'schema':model.VERSION,'kind':'campaign','execution_enabled':True,'technical_fake_only':technical,'arms':arms,'raw_cap_per_method':raw_cap,
       'planning_seed':7,'generation_seed':7,'initial_layout':None,'model_settings':arm['model_settings'],'image_sha256':arm['image_sha256'],
       'common_validator':engine.pilot.validator_contract(),'objective':arm['objective'],'catalog_sha256':engine.model.selector.CATALOG_SHA256,
       'generation_seeds':list(range(7,7+generations)),'no_smoke_candidates_imported':True,
       'transport':'one reduced batch request per Base/RCP generation, six reserved slots; strict local array->pose decoder; no repairs',
       'accounting':'raw algorithm draws/rejections/resamples separately; all six API reservations close on terminal reply; missing/malformed outputs invalid, extras archived/counted; API error is zero generated proposals, six closed infrastructure reservations; sealed slots never replaced',
       'GA':'unchanged final2 generation: complete-only J tournament; uniform gate-admitted parents without J; independent broad draw when none',
       'cache':'disabled; duplicates count and admitted duplicates are physically reevaluated with fresh planning',
       'API_retry':'unchanged adopted adapter settings, transient statuses only; HTTP400 never retried; no resend across processes of an uncertain API operation',
       'first_generation_review':{'barrier':'all four methods finish generation0 before any generation1','criteria':['manifest/code/input/seal/journal integrity','six rows closed per method','no infrastructure error or unresolved operation','Base/RCP JSON/envelope/six count pass','all received entries/raw draws accounted and within cap','schema/image/model/budgets identical; own feedback only'],'not_criteria':['number feasible','best J','domain acceptance rate'],'failure':'stop, preserve root; no protocol edits or automatic replacements'},
       'maximum_physical_wall_s':4*6*generations*1800,'maximum_logical_API_requests':2*generations,'maximum_API_attempts':2*generations*arm['model_settings']['api_max_attempts'],
       'stop':'first generation technical barrier; admission cap; fatal/retry-exhausted API; physical infrastructure error; integrity failure; 30-slot per-method cap'}
    atomic_json(root/'protocol.json',m);(root/'protocol.sha256').write_text(sha(root/'protocol.json')+'\n',encoding='ascii')
    publish(root);verify(root);return m


def verify(root):
    root=Path(root).resolve();base.check_branch();m=read(root/'protocol.json')
    if sha(root/'protocol.json')!=(root/'protocol.sha256').read_text().strip() or m['schema']!=model.VERSION:raise ValueError('final3_protocol_integrity')
    for method,arm in m['arms'].items():
        if sha(root/method/'manifest.json')!=arm['manifest_sha256'] or sha(root/method/'initial_prompt.txt')!=arm['initial_prompt_sha256']:raise ValueError('final3_arm_integrity')
        with bound(method,root/method):engine.verified(root/method)
    return m


def sealed(path,value):
    save(path,{'payload':value,'sha256':fingerprint(value)})


def unsealed(path):
    value=read(path)
    if fingerprint(value['payload'])!=value['sha256']:raise ValueError('raw_or_gate_integrity')
    return value['payload']


def extract_feedback(arm,row):
    value=base.extract(arm,row)
    if row.get('evaluation_root'):return value
    compact=Path(arm)/f'generation_{row["generation"]:03d}'/f'proposal_{row["index"]:03d}'/'compact_preflight.json'
    if not compact.exists():return value
    gate=engine.reconstruct(compact)['gate']
    value['domain_failure_details']=gate['domain']['failure_details']
    value['reachability_certificate']=gate['reachability']
    value['evidence_sha256'][str(compact)]=sha(compact)
    definition=engine.model.selector.model.load_case2_domain_definition()
    from dataclasses import asdict
    boxes={name:[asdict(b) for b in parts] for name,parts in definition.footprints}
    for failure in value['domain_failure_details']:
        if failure['code']!='resource_footprints_overlap':continue
        a,b=failure['resources']
        for ia,ba in enumerate(boxes[a]):
            for ib,bb in enumerate(boxes[b]):
                measure=base.measured.overlap(base.measured.corners(value['layout'][a],ba),base.measured.corners(value['layout'][b],bb))
                if measure:value['overlaps'].append({'resources':[a,b],'components':[ia,ib],**measure})
    return value


def generate_batch(arm,d,context,manifest,client,sleep_fn):
    receipt=_original_generate(arm,d,context,manifest,client,sleep_fn)
    path=d/'batch_accounting_v3.json'
    if path.exists():
        value=unsealed(path)
        if value['API_receipt_sha256']!=sha(d/'api.json'):raise ValueError('batch_API_receipt_changed')
        return value
    terminal_error=receipt['outcome']=='infrastructure_error'
    if terminal_error:
        ledger=model.reduced.http_error(None)
    else:
        raw=read(d/receipt['response'])
        text=raw.get('text')
        if not text:text=json.dumps(raw['parsed'],sort_keys=True,separators=(',',':')) if raw.get('parsed') is not None else ''
        ledger=model.reduced.consume(text)
    value={'outcome':'received','API_terminal_error':terminal_error,'ledger':ledger,'API_receipt_sha256':sha(d/'api.json'),
           'response':receipt.get('response'),'response_sha256':receipt.get('response_sha256'),'error':receipt.get('error'),
           'returned_count':receipt.get('returned_count'),'reserved_slots':6}
    sealed(path,value);return value


def proposal_batch(d,index,batch):
    directory=d/f'proposal_{index:03d}';directory.mkdir(exist_ok=True)
    if (directory/'proposal.json').exists():return directory,read(directory/'proposal.json')
    slot=batch['ledger']['slots'][index]
    record={'outcome':'infrastructure_error' if batch['API_terminal_error'] else 'invalid_proposal',
            'candidate':None,'error':batch.get('error') or {'reason':slot.get('reason',slot.get('error_type','invalid_selector'))},
            'API_error_slot':batch['API_terminal_error'],'batch_accounting_sha256':sha(d/'batch_accounting_v3.json'),
            'raw_response':batch.get('response'),'raw_response_sha256':batch.get('response_sha256')}
    if slot.get('local_decode')=='pass':
        record.update(outcome='parsed',selector=slot['selector'],candidate=slot['candidate'],candidate_sha256=slot['candidate_sha256'],raw_selector=slot['raw_entry'])
        save(directory/'selector.json',slot['selector']);save(directory/'candidate_decoded.json',slot['candidate'])
    elif 'raw_entry' in slot:record['raw_selector']=slot['raw_entry']
    if 'raw_entry' in slot:save(directory/'raw_compact_selector.json',slot['raw_entry'])
    save(directory/'proposal.json',record);return directory,record


def generation_zero_evidence(root):
    values={};missing=[]
    for method in model.METHODS:
        arm=Path(root)/method;paths=sorted((arm/'generation_000').glob('proposal_*/summary.json'))
        if len(paths)!=6:missing.append(method)
        values[method]={'summaries':{str(p.relative_to(root)):sha(p) for p in paths}}
        api=arm/'generation_000/api.json'
        if api.exists():values[method]['API_receipt_sha256']=sha(api)
        ledger=arm/'generation_000/batch_accounting_v3.json'
        if ledger.exists():values[method]['batch_accounting_sha256']=sha(ledger)
    return values,missing


def review_ready(root):
    path=Path(root)/'technical_review_g0.json'
    if not path.exists():return False
    record=unsealed(path);evidence,_=generation_zero_evidence(root)
    if record['evidence']!=evidence or record['protocol_sha256']!=sha(Path(root)/'protocol.json'):raise ValueError('technical_review_evidence_changed')
    return record['status']=='PASS'


def technical_review(root):
    root=Path(root).resolve();verify(root);publish(root)
    evidence,missing=generation_zero_evidence(root)
    halted=[method for method in model.METHODS if (root/method/'halt.json').exists()]
    if missing and not halted:return {'status':'PENDING','missing_generation_zero':missing,'API_calls':0,'physical_evaluations':0}
    failures=[]
    if missing:failures.append('incomplete_first_generation:'+','.join(missing))
    for method in model.METHODS:
        arm=root/method;rows=[read(p) for p in sorted((arm/'generation_000').glob('proposal_*/summary.json'))]
        if any(r['category']=='infrastructure_error' for r in rows):failures.append(method+':infrastructure_error')
        if method in ('base','rcp'):
            ledger=arm/'generation_000/batch_accounting_v3.json'
            if not ledger.exists():failures.append(method+':missing_API_ledger');continue
            b=unsealed(ledger)['ledger']
            if b.get('JSON_parsing')!='pass' or b.get('envelope')!='pass' or b.get('six_selectors')!='pass':failures.append(method+':batch_contract')
        if any(arm.rglob('journal_pending.json')):failures.append(method+':pending_journal')
        for intent in arm.glob('generation_000/attempt_*_intent.json'):
            digest=read(intent)['request'].get('SDK_payload_sha256')
            if digest and digest!=sha(intent.with_name(intent.name.replace('_intent.json','_payload.json'))):raise ValueError('review_payload_integrity')
    if halted:failures.append('halted_methods:'+','.join(halted))
    decision={'status':'FAIL' if failures else 'PASS','failures':failures,'evidence':evidence,'protocol_sha256':sha(root/'protocol.json'),
              'criteria':'preregistered integrity/accounting only; no feasible-rate or J threshold; no policy update','API_calls':0,'physical_evaluations':0}
    sealed(root/'technical_review_g0.json',decision);return decision


def raw_records(arm):
    return [unsealed(p/'raw.json') for p in sorted((arm/'raw').glob('r[0-9]*')) if (p/'raw.json').exists()]


def algorithm_slot(arm,method,g,index,cap,parents):
    directory=arm/f'generation_{g:03d}'/f'proposal_{index:03d}';directory.mkdir(exist_ok=True)
    records=raw_records(arm)
    logdir=arm/'raw_journal';logdir.mkdir(exist_ok=True)
    journal=engine.Journal(logdir)
    events=[json.loads(line) for line in (logdir/'progress.jsonl').read_bytes().splitlines()] if (logdir/'progress.jsonl').exists() else []
    def record_event(kind,raw_id,path):
        known=next((e for e in events if e['kind']==kind and e.get('raw_id')==raw_id),None)
        if known:
            if known['artifact_sha256']!=sha(path):raise ValueError('raw_journal_artifact_integrity')
        else:
            journal.write(kind,raw_id=raw_id,artifact_sha256=sha(path))
            events.append({'kind':kind,'raw_id':raw_id,'artifact_sha256':sha(path)})
    def finish(raw,gate):
        candidate=engine.model.selector.decode(raw['selector'])
        record={'outcome':'parsed','selector':raw['selector'],'candidate':candidate,
            'candidate_sha256':fingerprint(candidate),'raw_id':raw['raw_id'],
            'raw_artifact_sha256':sha(arm/'raw'/f'r{raw["raw_id"]:06d}'/'raw.json'),
            'gate_sha256':sha(arm/'raw'/f'r{raw["raw_id"]:06d}'/'gate.json')}
        save(directory/'candidate_decoded.json',candidate);save(directory/'selector.json',raw['selector']);save(directory/'proposal.json',record)
        return directory,record
    definition=engine.model.selector.model.load_case2_domain_definition()
    checked=set()
    while True:
        matching=[r for r in records if r['generation']==g and r['target_slot']==index]
        for raw in matching:
            if raw['raw_id'] in checked:continue
            checked.add(raw['raw_id'])
            path=arm/'raw'/f'r{raw["raw_id"]:06d}'/'gate.json'
            gate=unsealed(path) if path.exists() else model.gate(raw['selector'],definition)
            sealed(path,gate)
            record_event('raw_recorded',raw['raw_id'],path.parent/'raw.json')
            record_event('raw_gate',raw['raw_id'],path)
            if gate['admitted']:return finish(raw,gate)
        if len(records)>=cap:return None,None
        raw_id=len(records)
        raw=model.propose(method,7,g,index,raw_id,parents,definition)
        duplicate=next((r for r in records if r['candidate_sha256']==raw['candidate_sha256']),None)
        raw['duplicate_of_raw']=duplicate['raw_id'] if duplicate else None
        path=arm/'raw'/f'r{raw_id:06d}';path.mkdir(parents=True,exist_ok=True)
        sealed(path/'raw.json',raw)  # durable draw before any gate
        records.append(raw)
        gate=model.gate(raw['selector'],definition);sealed(path/'gate.json',gate)
        record_event('raw_recorded',raw_id,path/'raw.json');record_event('raw_gate',raw_id,path/'gate.json')
        print(json.dumps({'event':'raw_gate','method':method,'raw_id':raw_id,'target_slot':[g,index],'category':gate['category']}),flush=True)
        if gate['admitted']:return finish(raw,gate)


def evaluate_slot(arm,d,g,index,record,output,evaluate,stop,fault=None,preflight_only=False):
    def tracked(*args):
        save(output/'physical_entry.json',{'candidate_sha256':record.get('candidate_sha256'),'backend':'fake' if evaluate else 'DIRECT'})
        return (evaluate or engine.pilot.native)(*args)
    def other(path,value):
        if Path(path)!=output/'summary.json':atomic_json(path,value)
    if record['outcome']=='parsed' and (preflight_only or not model.gate(record['selector'])['admitted']):
        gate=model.gate(record['selector'])
        category='preflight_admitted_no_physical' if gate['admitted'] else gate['category']
        row={'generation':g,'index':index,'selector':record['selector'],'candidate_sha256':record['candidate_sha256'],
            'category':category,'evaluation_status':category,'complete':False,'M':None,'J':None,
            'A':engine.model.selector.model.area(record['candidate']['layout'])['area_m2'],'evaluation_wall_s':0.,
            'failure_reasons':gate['domain']['failure_reasons'] if not gate['domain']['in_domain'] else [],
            'first_witness':{'certificate':gate['reachability']} if gate['category']=='reachability_rejected' else {},
            'scope':'common cheap gate rejection, before physical entry; unchanged domain/reachability'}
        report={**row,'gate':gate,'simulation_complete':False,'validation_complete':False,'makespan_s':None}
        compact=output/'compact_preflight.json'
        if compact.exists():
            if fingerprint(engine.reconstruct(compact))!=fingerprint(report):raise ValueError('preflight_compact_integrity')
        else:engine.save_compact(report,None,compact)
        row['sealed_artifact_sha256']={str(p.relative_to(output)):sha(p) for p in output.rglob('*') if p.is_file() and p.name!='summary.json'}
    else:
        with patch.object(engine,'atomic_json',other):row=_original_evaluate(arm,d,g,index,record,output,tracked,stop)
    if row is None:return None
    if fault:fault('after_child_evaluation')
    earlier=[read(p) for p in sorted(arm.glob('generation_*/proposal_*/summary.json')) if p!=output/'summary.json']
    duplicate=next((r for r in earlier if record.get('candidate_sha256') and r.get('candidate_sha256')==record['candidate_sha256']),None)
    if record.get('raw_id') is None and arm.name in ('base','rcp'):
        row['raw_entry_sha256']=fingerprint(record.get('raw_selector',record.get('selector')))
    row.update(method=arm.name,slot_id=f'{arm.name}/g{g}/s{index}',raw_id=record.get('raw_id',g*read(arm/'manifest.json')['config']['batch_size']+index),
        slot_sealed=True,raw_gate_admitted=record.get('outcome')=='parsed' and model.gate(record['selector'])['admitted'],
        duplicate_of=duplicate['slot_id'] if duplicate else None,cache_status='disabled',physics_executed=(output/'physical_entry.json').exists())
    row['physics_rerun']=bool(duplicate and row['physics_executed'])
    row['API_error_slot']=bool(record.get('API_error_slot'))
    atomic_json(output/'summary.json',row)
    return row


def publish(root):
    root=Path(root);m=read(root/'protocol.json');arms={}
    for method in model.METHODS:
        arm=root/method;rows=[read(p) for p in sorted(arm.glob('generation_*/proposal_*/summary.json'))]
        for row in rows:
            directory=arm/f'generation_{row["generation"]:03d}'/f'proposal_{row["index"]:03d}'
            engine.verify_seal(directory,row,arm)
            record=read(directory/'proposal.json')
            if record.get('batch_accounting_sha256') and record['batch_accounting_sha256']!=sha(directory.parent/'batch_accounting_v3.json'):raise ValueError('sealed_batch_ledger_integrity')
            if record.get('raw_response') and record['raw_response_sha256']!=sha(directory.parent/record['raw_response']):raise ValueError('sealed_API_response_integrity')
        raw=raw_records(arm)
        gates=[unsealed(p/'gate.json') for p in sorted((arm/'raw').glob('r[0-9]*')) if (p/'gate.json').exists()]
        api=engine.api_accounting(arm)
        if method in ('base','rcp'):
            raw_count=sum(b.get('returned_count') or 0 for b in api['batches'])
        else:raw_count=len(raw)
        ranks=model.old.previous.legacy.ranked(rows)
        for p in arm.rglob('progress.jsonl'):
            if (p.parent/'journal_pending.json').exists():continue
            _,_,last=engine.Journal._prefix(None,p.read_bytes())
            if p.parent.name=='raw_journal':
                for line in p.read_bytes().splitlines():
                    event=json.loads(line);name='raw.json' if event['kind']=='raw_recorded' else 'gate.json'
                    if event['artifact_sha256']!=sha(arm/'raw'/f'r{event["raw_id"]:06d}'/name):raise ValueError('raw_journal_hash_mismatch')
            if last!=read(p.parent/'status.json')['last_progress']:raise ValueError('journal_status_integrity')
        results_payload={'rows':rows,'generations':[]}
        atomic_json(arm/'results.json',{'schema':model.VERSION+'_'+method,'payload':results_payload,'sha256':fingerprint(results_payload),'consumed':len(rows),'best':ranks[0] if ranks else None,'API':api})
        arms[method]={'proposal_slots_total':m['arms'][method]['slots'],'proposal_slots_sealed':len(rows),
            'raw_draws_or_received':raw_count,'raw_cap':m['raw_cap_per_method'],
            'raw_gate_rejections':sum(not g['admitted'] for g in gates),
            'raw_duplicates':sum(r.get('duplicate_of_raw') is not None for r in raw) if method in ('random','ga') else sum(r.get('duplicate_of') is not None for r in rows),
            'raw_count_unknown_batches':sum(b.get('outcome')=='invalid_batch' and b.get('returned_count') is None for b in api['batches']),
            'API_failed_requests':sum(b.get('outcome')=='infrastructure_error' for b in api['batches']),
            'proposal_slots_bound':len(list(arm.glob('generation_*/proposal_*/proposal.json'))),
            'raw_resampling_draws':len(raw)-len({(r['generation'],r['target_slot']) for r in raw}),
            'raw_gate_pending':len(raw)-len(gates),
            'physical_validator_entries':len(list(arm.glob('generation_*/proposal_*/physical_entry.json'))),
            'complete_cycles':len(ranks),'best':ranks[0] if ranks else None,
            'API_logical_requests':len(api['batches']) if method in ('base','rcp') else 0,'API_attempts':api['attempts'],'API':api,
            'model_proposal_slots_consumed':sum(0 if r['category']=='infrastructure_error' and r.get('API_error_slot') else 1 for r in rows),'technical_review_pending':not (root/'technical_review_g0.json').exists(),
            'halt':read(arm/'halt.json') if (arm/'halt.json').exists() else None,'rows':rows}
    for method in ('base','rcp'):
        arms[method]['reduced_batches']=[{'generation':p.parent.name,**unsealed(p)['ledger']} for p in sorted((root/method).glob('generation_*/batch_accounting_v3.json'))]
    payload={'methods':arms};atomic_json(root/'progress.json',{'payload':payload,'sha256':fingerprint(payload)})
    return arms


def run(root,method,*,client=None,evaluate=None,stop=None,sleep_fn=time.sleep,fault=None):
    root=Path(root).resolve();m=verify(root)
    if not m['execution_enabled']:raise ValueError('campaign_disabled')
    if (client is not None or evaluate is not None)!=m['technical_fake_only']:raise ValueError('fake_real_mixing')
    if method not in model.METHODS:raise ValueError('method')
    arm=root/method;lock=arm/'final3_manager';lock.mkdir(exist_ok=True)
    with engine.Journal(lock)._writer(),bound(method,arm):
        for intent in arm.glob('generation_*/attempt_*_intent.json'):
            recorded=read(intent)['request'].get('SDK_payload_sha256')
            if recorded and sha(intent.with_name(intent.name.replace('_intent.json','_payload.json')))!=recorded:raise ValueError('SDK_payload_integrity')
        if (arm/'halt.json').exists():
            halt=read(arm/'halt.json')
            if halt.get('receipt_sha256') and sha(arm/f'generation_{halt["request_generation"]:03d}'/'api.json')!=halt['receipt_sha256']:raise ValueError('API_receipt_integrity')
            return publish(root)[method]
        config=m['arms'][method];previous=[]
        for g in range(config['generations']):
            if g>0 and not review_ready(root):return publish(root)[method]
            d,context=engine.generation_context(arm,g,read(arm/'manifest.json'),previous)
            current=[];parents=[]
            for row in previous:
                if method in ('random','ga') and row.get('raw_id') is not None:
                    path=arm/'raw'/f'r{row["raw_id"]:06d}';raw=unsealed(path/'raw.json')
                    parents.append({**raw,'gate':unsealed(path/'gate.json'),'result':row})
            batch=None
            if method in ('base','rcp'):
                batch=engine.generate(arm,d,context,read(arm/'manifest.json'),client,sleep_fn)
                if sum(b.get('returned_count') or 0 for b in engine.api_accounting(arm)['batches'])>m['raw_cap_per_method']:
                    atomic_json(arm/'halt.json',{'reason':'API_raw_cap_violation_all_entries_preserved'});return publish(root)[method]
            for index in range(config['batch_size']):
                output=d/f'proposal_{index:03d}';summary=output/'summary.json'
                if summary.exists():
                    row=read(summary);engine.verify_seal(output,row,arm);current.append(row);continue
                if stop and stop():return publish(root)[method]
                if method in ('random','ga'):
                    output,record=algorithm_slot(arm,method,g,index,m['raw_cap_per_method'],parents)
                    if record is None:
                        atomic_json(arm/'halt.json',{'reason':'admission_budget_exhausted','raw_used':len(raw_records(arm)),
                            'pending_slot':[g,index],'slot_replaced':False});return publish(root)[method]
                else:output,record=proposal_batch(d,index,batch)
                if fault:fault('after_proposal_binding')
                row=evaluate_slot(arm,d,g,index,record,output,evaluate,stop,fault,config['preflight_only'])
                if row is None:return publish(root)[method]
                current.append(row)
                print(json.dumps({'event':'proposal_slot_sealed','method':method,'generation':g,'index':index,'category':row['category'],'physics':row['physics_executed']}),flush=True)
                publish(root)
                if row['category']=='infrastructure_error' and not (batch and batch.get('API_terminal_error')):
                    atomic_json(arm/'halt.json',{'reason':'physical_infrastructure_error','sealed_slot':[g,index]});return publish(root)[method]
            previous=current
            if batch and batch.get('API_terminal_error'):
                atomic_json(arm/'halt.json',{'reason':'API_infrastructure_error','request_generation':g,'receipt_sha256':sha(d/'api.json'),'reserved_slots_closed':6,'model_proposals_received':0});return publish(root)[method]
            if g==0:
                save(d/'technical_boundary.json',{'generation':0,'rows_sha256':fingerprint(current),'slots_closed':len(current)})
                if not review_ready(root):return publish(root)[method]
        return publish(root)[method]


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare-campaign','verify','resume','review-first-generation'))
    p.add_argument('--root',type=Path,required=True);p.add_argument('--method',choices=model.METHODS);p.add_argument('--execute-campaign',action='store_true')
    a=p.parse_args()
    if a.mode=='prepare-campaign':value=prepare(a.root)
    elif a.mode=='verify':value={'integrity':'PASS','kind':verify(a.root)['kind']}
    elif a.mode=='review-first-generation':value=technical_review(a.root)
    else:
        if not a.execute_campaign or not a.method:p.error('--execute-campaign and --method required')
        value=run(a.root,a.method)
    print(json.dumps(value,indent=2))


if __name__=='__main__':main()
