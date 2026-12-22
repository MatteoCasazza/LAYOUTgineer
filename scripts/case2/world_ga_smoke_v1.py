"""Explicit 22-slot technical smoke: new world refinement and literal Case1 selection. No physical evaluator entry point."""
from thesis.proposers.rcp_resources import source_reference_hash
import sys,json,copy,time,argparse,difflib,math,csv
from pathlib import Path
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import vlm_self_incumbent_v2 as previous
from thesis.experiments import world_refinement_v3 as world
from thesis.experiments import ga_case1_selection_v1 as ga
old=previous.old;read=old.read;sha=old.sha;unseal=old.unsealed
VERSION='case2_world_GA_technical_smoke_v1';METHODS=('base','rcp','ga');BASE_PATHS=tuple(previous.hashes());SOURCE=ROOT/'results/case2/sv2';GA_SOURCE=ROOT/'results/case2/s5'


def hashes():
    paths=list(BASE_PATHS)+[str(Path(m.__file__).relative_to(ROOT).as_posix()) for m in (world,ga)]+[Path(__file__).relative_to(ROOT).as_posix()]
    return {p:source_reference_hash(p,ROOT,sha) for p in paths}


def snapshot():return {n:previous.frozen.inventory(ROOT/'results/case2'/n) for n in ('s5','s5c1','sv2')}


def put(p,v):
    if p.exists():
        if old.legacy.fingerprint(unseal(p))!=old.legacy.fingerprint(v):raise ValueError('immutable_smoke_conflict:'+str(p))
    else:old.sealed(p,v)


def context():
    origin=dict(VLM={},GA={});pair={}
    for method in ('base','rcp'):
        history=[r for r in old.legacy.rows(SOURCE,method) if r['generation']<4];prior=[r for r in history if r['generation']==3]
        proto=world.Protocol(method,history=history,proof=lambda row,m=method:previous.saved_proof(SOURCE,m,row))
        before=previous.model.Protocol(method,history=history,proof=lambda row,m=method:previous.saved_proof(SOURCE,m,row))
        feedback=proto.feedback(prior,2);old_feedback=before.feedback(prior,2);image=read(SOURCE/method/'context/manifest.json')
        text=proto.prompt(image,6,4,feedback);oldtext=before.prompt(image,6,4,old_feedback)
        assert feedback['best_cumulative'] is not None
        origin['VLM'][method]=dict(source_boundary=4,generation_seed=111,history=history,previous=prior,incumbent=feedback['best_cumulative'],result_pins={str(SOURCE/method/f'generation_{r["generation"]:03d}'/f'proposal_{r["index"]:03d}'/'summary.json'):sha(SOURCE/method/f'generation_{r["generation"]:03d}'/f'proposal_{r["index"]:03d}'/'summary.json') for r in history})
        pair[method]=dict(feedback=feedback,prompt=text,previous_prompt=oldtext,diff=''.join(difflib.unified_diff(oldtext.splitlines(keepends=True),text.splitlines(keepends=True),fromfile=method+'_sv2_same_context',tofile=method+'_world_v3')))
    parents=[dict(**unseal(p.parent/'raw.json'),result=read(p)) for p in sorted((GA_SOURCE/'ga/generation_001').glob('proposal_*/summary.json'))]
    assert len(parents)==10
    origin['GA']=dict(source_generation=1,new_generation=2,seed=7,parents=parents,source_pins={str(p):sha(p) for p in sorted((GA_SOURCE/'ga/generation_001').glob('proposal_*/*.json')) if p.name in ('raw.json','summary.json','proposal.json')})
    return origin,pair


@contextmanager
def bound(root,method):
    root=Path(root);frozen=(root/'context'/(method+'_prompt.txt')).read_text(encoding='utf-8')
    class Frozen(world.Protocol):
        def __init__(self,method,extract=None):super().__init__(method,extract);self.VERSION=world.VERSION+'_technical_'+method
        def prompt(self,image_manifest,count,generation,prior=None):
            if count!=6 or generation!=0:raise ValueError('single_refinement_batch_only')
            return frozen
    adapter=SimpleNamespace(**{k:v for k,v in vars(old.model).items() if not k.startswith('__')});adapter.Protocol=Frozen;adapter.__file__=world.__file__
    with old.scoped(),patch.object(old.legacy,'model',adapter),patch.object(old.legacy,'code_hashes',hashes):
        with old.legacy.bound(method,root/method):yield


def prepare(root,*,technical=False):
    root=Path(root).resolve();old.legacy.common.base.check_branch()
    if root.exists():raise ValueError('fresh_technical_smoke_root_required')
    protected=snapshot();origin,pair=context();root.mkdir(parents=True);(root/'context').mkdir();(root/'journal').mkdir();(root/'ga').mkdir()
    put(root/'origin.json',origin);put(root/'protected_inventory.json',protected);arms={}
    for method in ('base','rcp'):
        value=pair[method]
        for suffix,key in (('_prompt.txt','prompt'),('_previous_prompt.txt','previous_prompt'),('_prompt.diff','diff')):(root/'context'/(method+suffix)).write_text(value[key],encoding='utf-8')
        old.legacy.save(root/'context'/(method+'_feedback.json'),value['feedback'])
        with bound(root,method):child=old.engine.prepare(root/method,SOURCE/method/'context/scene.png',SOURCE/method/'context/manifest.json',batch_size=6,generations=1,seed=111)
        d=root/method/'generation_000';d.mkdir()
        for suffix,name in (('_prompt.txt','prompt.txt'),('_feedback.json','feedback.json')):(d/name).write_bytes((root/'context'/(method+suffix)).read_bytes())
        ctx=dict(schema='case2_vlm_generation_v1',generation=0,parent_manifest_sha256=sha(root/method/'manifest.json'),prompt_sha256=sha(d/'prompt.txt'),feedback_sha256=sha(d/'feedback.json'),image_sha256=child['image_sha256'],seed=111,count=6,source_boundary_generation=4,previous_rows_sha256=old.legacy.fingerprint(origin['VLM'][method]['previous']))
        old.legacy.save(d/'manifest.json',ctx)
        arms[method]=dict(slots=6,manifest_sha256=sha(root/method/'manifest.json'),context_sha256={p.name:sha(p) for p in (root/'context').glob(method+'*')},generation_context_sha256=sha(d/'manifest.json'))
    m=dict(schema=VERSION,arms=arms,GA_slots=10,planned_slots=22,technical_fake_only=technical,code_sha256=hashes(),origin_sha256=sha(root/'origin.json'),protected_inventory_sha256=sha(root/'protected_inventory.json'),VLM_generation_seed=111,GA_generation_seed=7,planning_seed=7,physical_budget_reference_s=[120,600,1800],validator=child['validator'],preflight=child['reachability_preflight'],objective=child['objective'],model_settings=child['model_settings'],image_sha256=child['image_sha256'],schema_sha256=child['response_schema_sha256'],catalog_sha256=child['catalog_sha256'],evaluator_reference='HandoffCase2Evaluator unchanged; NEVER invoked by this technical runner',maximum_physical_evaluations=0,max_logical_API_requests=2,max_API_attempts=10,max_HTTP_backoff_allowance_s=2250,wall_limit_s=3600,
        boundary='Fresh technical continuation: Base/RCP from own sv2 g0..g3 only, one new g4 batch each; GA ten new generation2 offspring from actual s5 g1 parent population. Historic scores are context only, not new results.',
        fixed='Same model/PNG/schema/decoder/evaluator/planning seed/timing/budgets as sv2/s5. No trajectories or checkpoints imported. No new J or M: every smoke result remains physically unevaluated.',
        local_policy='Intent slots0..2 local,3..5 exploratory. Max XY<=0.05m and max yaw<=0.05rad are diagnostic targets only. Never repair/replace/reject because target missed.',
        GA_policy='Literal Case1 _choose_parent only; complete replay PASS J or None, uniform fallback. Two parent draws, arithmetic/circular crossover, mutations and order mutation stay unchanged from Case2, including crossover with0/1 known J.',
        accounting='22 planned slots, every raw output/invalid/duplicate/missing/API error consumes reserved slot. Overflow archived separately. API delivery uncertainty stops automatic resend. Raw/candidate/hash/pose/locality retained.',
        stop='One new batch per VLM method and ten GA genotypes, or1h cooperative measured resume wall before new operation; running operation may overrun. No next generation or physical execution exists.',historical_results_counted_as_new=False,checkpoint_imported=False)
    put(root/'manifest.json',m);(root/'manifest.sha256').write_text(sha(root/'manifest.json')+'\n');verify(root);return publish(root)


def verify(root):
    root=Path(root);m=unseal(root/'manifest.json');origin=unseal(root/'origin.json')
    if m['schema']!=VERSION or sha(root/'manifest.json')!=(root/'manifest.sha256').read_text().strip() or m['code_sha256']!=hashes():raise ValueError('smoke_manifest_code_changed')
    if sha(root/'origin.json')!=m['origin_sha256'] or sha(root/'protected_inventory.json')!=m['protected_inventory_sha256'] or snapshot()!=unseal(root/'protected_inventory.json'):raise ValueError('historical_origin_changed')
    for method,am in m['arms'].items():
        child=root/method;d=child/'generation_000'
        if sha(child/'manifest.json')!=am['manifest_sha256'] or sha(d/'manifest.json')!=am['generation_context_sha256']:raise ValueError('child_manifest_changed')
        for name,h in am['context_sha256'].items():
            if sha(root/'context'/name)!=h:raise ValueError('frozen_prompt_changed')
        if (d/'prompt.txt').read_bytes()!=(root/'context'/(method+'_prompt.txt')).read_bytes() or read(d/'feedback.json')!=read(root/'context'/(method+'_feedback.json')):raise ValueError('request_prompt_changed')
        with bound(root,method):old.engine.verified(child)
        for p in d.glob('attempt_*_intent.json'):
            h=read(p)['request'].get('SDK_payload_sha256')
            if h and sha(p.with_name(p.name.replace('_intent.json','_payload.json')))!=h:raise ValueError('SDK_payload_changed')
        if (d/'batch_accounting_v3.json').exists():
            receipt=read(d/'api.json')
            if receipt.get('response') and sha(d/receipt['response'])!=receipt['response_sha256']:raise ValueError('raw_API_response_changed')
            if receipt.get('returned_batch_sha256') and sha(d/'returned_batch.json')!=receipt['returned_batch_sha256']:raise ValueError('returned_batch_changed')
            batch=unseal(d/'batch_accounting_v3.json')
            if len(batch['ledger']['slots'])!=6 or batch['API_receipt_sha256']!=sha(d/'api.json'):raise ValueError('API_ledger_changed')
    for p in root.glob('*/slots/*/summary.json'):
        row=unseal(p)
        for relative,h in row['artifacts'].items():
            if sha(p.parent/relative)!=h:raise ValueError('slot_artifact_changed')
        record=unseal(p.parent/'proposal.json') if row['method']=='ga' else read(p.parent/'proposal.json')
        # GA proposal is envelope-sealed, VLM proposal is an ordinary pinned artifact.
        if record.get('candidate_sha256') and old.legacy.fingerprint(record['candidate'])!=record['candidate_sha256']:raise ValueError('decoded_candidate_hash_changed')
        if record.get('genotype') is not None and old.legacy.fingerprint(record['genotype'])!=row['genotype_sha256']:raise ValueError('genotype_binding_changed')
        if row['M'] is not None or row['J'] is not None or row['physics_executed']:raise ValueError('technical_smoke_scored')
    for p in root.rglob('progress.jsonl'):
        if p.with_name('journal_pending.json').exists():raise ValueError('explicit_journal_recovery_required')
        _,_,last=old.engine.Journal._prefix(None,p.read_bytes())
        if last!=read(p.with_name('status.json'))['last_progress']:raise ValueError('smoke_journal_changed')
    log=root/'journal/progress.jsonl'
    if log.exists():
        for line in log.read_bytes().splitlines():
            e=__import__('json').loads(line)
            if e['kind']=='slot_sealed':
                method,_,index=e['slot'].split('/');p=root/method/'slots'/('s'+index[1:].zfill(2))/'summary.json'
                if sha(p)!=e['summary_sha256']:raise ValueError('slot_event_binding_changed')
            elif e['kind']=='batch_received':
                d=root/e['method']/'generation_000'
                if sha(d/'api.json')!=e['receipt_sha256'] or sha(d/'batch_accounting_v3.json')!=e['ledger_sha256']:raise ValueError('batch_event_binding_changed')
    return m


def publish(root):
    root=Path(root);methods={}
    for method,total in (('base',6),('rcp',6),('ga',10)):
        rr=[unseal(p) for p in sorted((root/method/'slots').glob('*/summary.json'))];d=root/method/'generation_000'
        consumed=10 if method=='ga' and list((root/method/'slots').glob('*/genotype.json')) else (6 if method!='ga' and ((d/'api.json').exists() or list(d.glob('attempt_*_intent.json'))) else 0)
        if method=='ga':consumed=len(list((root/method/'slots').glob('*/genotype.json')))
        methods[method]=dict(planned=total,consumed=consumed,sealed=len(rr),pending=consumed-len(rr),unconsumed=total-consumed,admitted=sum(r['admitted'] for r in rr),nonlocal_local_intent=sum(r['intent']=='local' and r['locality']['local_target_met'] is False for r in rr),categories={k:sum(r['category']==k for r in rr) for k in {r['category'] for r in rr}},best_J=None,physics_executed=0,rows=rr)
        if method!='ga':
            methods[method]['API']=old.engine.api_accounting(root/method)
            methods[method]['overflow_outputs_consumed']=len(unseal(d/'overflow.json')['extra_entries']) if (d/'overflow.json').exists() else 0
        else:methods[method]['overflow_outputs_consumed']=0
    starts=list((root/'invocations').glob('*/start.json'));unknown=[str(p.parent) for p in starts if not p.with_name('finish.json').exists()];wall=sum(unseal(p.with_name('finish.json'))['wall_s'] for p in starts if p.with_name('finish.json').exists())
    state=dict(schema=VERSION,raw_outputs_consumed_including_overflow=sum(x['consumed']+x['overflow_outputs_consumed'] for x in methods.values()),methods=methods,planned=22,consumed=sum(m['consumed'] for m in methods.values()),sealed=sum(m['sealed'] for m in methods.values()),wall_s=wall,unclosed_invocations=unknown,halt=unseal(root/'halt.json') if (root/'halt.json').exists() else None,no_physical_execution=True)
    old.legacy.atomic_json(root/'progress.json',dict(payload=state,sha256=old.legacy.fingerprint(state)))
    rr=[row for item in methods.values() for row in item['rows']]
    if rr:
        keys=['slot_id','method','index','intent','category','admitted','genotype_sha256','candidate_sha256','duplicate_of','source_context_duplicate_of','genotype','decoded_world_selector','locality','M','A','J']
        with (root/'results.csv').open('w',newline='',encoding='utf-8-sig') as f:
            writer=csv.DictWriter(f,keys);writer.writeheader();writer.writerows({k:json.dumps(row.get(k)) if isinstance(row.get(k),(dict,list)) else row.get(k) for k in keys} for row in rr)
    return state


def seal_slot(root,method,index,record,output,origin):
    if (output/'summary.json').exists():return unseal(output/'summary.json')
    selector=record.get('selector');gate=old.model.gate(selector) if record.get('outcome')=='parsed' else dict(admitted=False,category=record.get('outcome'))
    best=origin['VLM'][method]['incumbent'] if method!='ga' else None
    raw=record.get('genotype');genes=raw.get('genes') if isinstance(raw,dict) else None
    if type(genes) is not list or len(genes)!=21 or any(type(x) not in (int,float) or not math.isfinite(x) for x in genes):genes=None
    locality=world.displacement((record.get('candidate') or {}).get('layout'),best['decoded_world_selector']['layout'] if best else None,genes,best['selector']['genes'] if best else None)
    # Locality never changes gate/admission/category.
    put(output/'gate.json',gate);put(output/'locality.json',locality)
    existing=[unseal(p) for p in root.glob('*/slots/*/summary.json')];duplicate=next((r['slot_id'] for r in existing if record.get('candidate_sha256') and r.get('candidate_sha256')==record['candidate_sha256']),None)
    history=origin['VLM'][method]['history'] if method!='ga' else [p['result'] for p in origin['GA']['parents']]
    historical=next((r['slot_id'] for r in history if record.get('candidate_sha256') and r.get('candidate_sha256')==record['candidate_sha256']),None)
    row=dict(source_context_duplicate_of=historical,slot_id=f'{method}/new/s{index}',method=method,index=index,intent=('local' if index<3 else 'exploratory') if method!='ga' else 'GA',category='preflight_admitted_not_evaluated' if gate['admitted'] else gate['category'],admitted=gate['admitted'],genotype=record.get('genotype'),genotype_sha256=old.legacy.fingerprint(record['genotype']) if record.get('genotype') is not None else None,candidate_sha256=record.get('candidate_sha256'),decoded_world_selector=selector,locality=locality,duplicate_of=duplicate,M=None,A=None,J=None,physics_executed=False,artifacts={p.name:sha(p) for p in output.glob('*.json') if p.name!='summary.json'})
    put(output/'summary.json',row);return row


def resume(root,*,method,execute=False,clients=None,sleep_fn=time.sleep,fault=None,clock=time.perf_counter):
    root=Path(root);began=clock();m=unseal(root/'manifest.json')
    if method not in METHODS or not execute:raise ValueError('explicit_method_execute_required')
    if m['technical_fake_only']!=(clients is not None):raise ValueError('fake_real_mixing')
    manager=root/'manager';manager.mkdir(exist_ok=True)
    with old.engine.Journal(manager)._writer(),previous.frozen.integrity_cache():
        for pending in root.rglob('journal_pending.json'):old.engine.Journal(pending.parent).recover()
        verify(root);state=publish(root)
        if state['halt']:return state
        if state['unclosed_invocations']:
            put(root/'halt.json',dict(reason='uncertain_process_no_automatic_resend'));return publish(root)
        inv=root/'invocations'/str(time.time_ns());inv.mkdir(parents=True);put(inv/'start.json',dict(method=method,started_unix_s=time.time()))
        def available():return state['wall_s']+clock()-began<m['wall_limit_s']
        try:
            if not available():return None
            origin=unseal(root/'origin.json');(root/method/'slots').mkdir(exist_ok=True)
            if method!='ga':
                d=root/method/'generation_000'
                with bound(root,method):batch=old.engine.generate(root/method,d,read(d/'manifest.json'),read(root/method/'manifest.json'),(clients or {}).get(method),sleep_fn)
                old.legacy.emit(root,'batch:'+method,'batch_received',method=method,receipt_sha256=sha(d/'api.json'),ledger_sha256=sha(d/'batch_accounting_v3.json'))
                if fault:fault('after_response',method)
                if batch['ledger'].get('extra_entries'):put(d/'overflow.json',dict(extra_entries=batch['ledger']['extra_entries'],physics_executed=False))
            for i in range(10 if method=='ga' else 6):
                if not available():return None
                output=root/method/'slots'/f's{i:02d}';output.mkdir(exist_ok=True)
                if (output/'summary.json').exists():
                    old.legacy.emit(root,'sealed:'+method+str(i),'slot_sealed',slot=f'{method}/new/s{i}',summary_sha256=sha(output/'summary.json'));continue
                if method=='ga':
                    path=output/'genotype.json'
                    if not path.exists():put(path,ga.propose('ga',7,2,i,20+i,origin['GA']['parents']))
                    raw=unseal(path);decodedpath=output/'constructive_decode.json'
                    if not decodedpath.exists():put(decodedpath,old.model.decoder.decode(raw['genotype'],'ga',f'new_ga_{i}'))
                    decoded=unseal(decodedpath);record=dict(outcome='parsed' if decoded['category']=='constructed' else decoded['category'],genotype=raw['genotype'],candidate=decoded.get('candidate'),candidate_sha256=decoded.get('candidate_sha256'),selector=old.model.world_selector(decoded) if decoded.get('candidate') else None)
                    put(output/'proposal.json',record)
                else:
                    # Existing six-slot decoder persists raw SDK response, selector and construction.
                    with bound(root,method):upstream,record=old.constructive_proposal(d,i,batch)
                    for p in upstream.glob('*.json'):
                        dest=output/p.name
                        if not dest.exists():dest.write_bytes(p.read_bytes())
                        elif dest.read_bytes()!=p.read_bytes():raise ValueError('proposal_copy_changed')
                if fault:fault('after_decode',method+'/'+str(i))
                row=seal_slot(root,method,i,record,output,origin)
                if fault:fault('after_summary',method+'/'+str(i))
                old.legacy.emit(root,'sealed:'+method+str(i),'slot_sealed',slot=row['slot_id'],summary_sha256=sha(output/'summary.json'))
                print(json.dumps(dict(method=method,slot=i,category=row['category'],intent=row['intent'],local_target_met=row['locality']['local_target_met'],J=None)),flush=True)
        finally:put(inv/'finish.json',dict(method=method,wall_s=clock()-began));publish(root)
    return publish(root)


def review(root):
    verify(root);state=publish(root);failures=[]
    if state['sealed']!=22:failures.append('pending_slots')
    if state['halt'] or state['unclosed_invocations']:failures.append('uncertain_operation')
    for method in ('base','rcp'):
        d=Path(root)/method/'generation_000'
        if not (d/'api.json').exists():failures.append(method+':no_response');continue
        ledger=unseal(d/'batch_accounting_v3.json')['ledger']
        if any(ledger.get(k)!='pass' for k in ('JSON_parsing','envelope','six_selectors')):failures.append(method+':batch_contract')
    return dict(status='PASS' if not failures else 'PENDING_or_FAIL',failures=failures,counts={k:{f:v[f] for f in ('consumed','sealed','admitted','nonlocal_local_intent','overflow_outputs_consumed')} for k,v in state['methods'].items()},locality_not_a_gate=True,physical_evaluations=0)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','review','resume'));p.add_argument('--root',type=Path,default=ROOT/'results/case2/wg1');p.add_argument('--method',choices=METHODS);p.add_argument('--execute',action='store_true');a=p.parse_args()
    with previous.frozen.integrity_cache():
        if a.mode=='prepare':state=prepare(a.root)
        elif a.mode=='verify':verify(a.root);state=dict(integrity='PASS')
        elif a.mode=='status':verify(a.root);state=publish(a.root)
        elif a.mode=='review':state=review(a.root)
        else:state=resume(a.root,method=a.method,execute=a.execute) or unseal(a.root/'progress.json')
    if 'methods' in state:state={**state,'methods':{m:{k:v for k,v in value.items() if k!='rows'} for m,value in state['methods'].items()}}
    print(json.dumps(state,indent=2))

if __name__=='__main__':main()
