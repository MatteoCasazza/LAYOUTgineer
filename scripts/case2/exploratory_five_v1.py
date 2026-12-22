"""Exploratory Case2 N=5, versioned feedback, measured cooperative wall, no replacements."""
import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import sys
import time
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import iteration_cost_pilot_v1 as legacy
import technical_continuation_wall_v1 as history
import feedback_certificate_v5 as feedback
from thesis.experiments import exploratory_five_v1 as model
engine=legacy.engine
read,sha,sealed,unsealed=legacy.read,legacy.sha,legacy.sealed,legacy.unsealed
VERSION='case2_exploratory_five_runner_v1'
METHODS=legacy.METHODS
legacy_hashes=legacy.code_hashes
legacy_model_file=Path(legacy.model.__file__)


def hashes():
    result=legacy_hashes()
    for p in (Path(__file__),Path(model.__file__),Path(feedback.__file__),legacy_model_file):result[p.relative_to(ROOT).as_posix()]=sha(p)
    return result


def extract(arm,row):
    d=Path(arm)/f'generation_{row["generation"]:03d}'/f'proposal_{row["index"]:03d}'
    engine.verify_seal(d.resolve(),row,Path(arm).resolve())
    return feedback.enrich(arm,row,legacy.common.extract_feedback(arm,row),engine)


@contextmanager
def scoped():
    with patch.object(legacy,'model',model),patch.object(legacy,'extract',extract),patch.object(legacy,'code_hashes',hashes):yield


def slots(g):return [('random',g,0)]+[(m,g,i) for m in METHODS[1:] for i in range(model.BATCHES[m])]


def snapshot():
    return {name:history.inventory(ROOT/'results/case2'/name) for name in ('ip2','it2','final3')}


def prepare(root,*,technical=False,wall_limit_s=28800):
    legacy.common.base.check_branch();root=Path(root).resolve()
    if root.exists():raise ValueError('fresh_root_required')
    if not 0<wall_limit_s<=28800:raise ValueError('finite_wall_limit')
    protected=snapshot();root.mkdir(parents=True);arms={}
    with scoped():
        for method in METHODS:
            with legacy.bound(method,root/method) as protocol:
                a=engine.prepare(root/method,legacy.common.base.IMAGE/'scene.png',legacy.common.base.IMAGE/'manifest.json',batch_size=model.BATCHES[method],generations=5,seed=7)
                text=protocol.prompt(read(root/method/'context/manifest.json'),model.BATCHES[method],0,None)
                (root/method/'initial_prompt.txt').write_bytes(text.encode())
            arms[method]={'slots':5*model.BATCHES[method],'batch_size':model.BATCHES[method],
                'manifest_sha256':sha(root/method/'manifest.json'),'initial_prompt_sha256':sha(root/method/'initial_prompt.txt')}
    sealed(root/'historical_inventory.json',protected)
    m={'schema':VERSION,'protocol':model.VERSION,'N':5,'seed':7,'planning_seed':7,'generation_seeds':[7,8,9,10,11],
        'technical_fake_only':technical,'arms':arms,'code_sha256':hashes(),'feedback_version':feedback.VERSION,
        'historical_inventory_sha256':sha(root/'historical_inventory.json'),'historical_results_imported':False,
        'physical_budget_s':[120,600,1800],'wall_limit_s':wall_limit_s,
        'wall_policy':'cooperative aggregate measured runner wall; checks before each new batch or physical evaluation; running operation finishes under its original candidate budget and may overrun; excludes idle between commands and process startup; not a rigid deadline',
        'ordering':'g=0..4: one independent Random draw, GA ten, Base six, RCP six; bind then physical queue by slot then random/ga/base/rcp; each cohort must close before next g',
        'Random':'exactly five independent draws; invalid consumes its draw; no generations or replacement',
        'GA':model.GA,'GA_no_J':'uniform tournament contestants/choice from previous ten; crossover only >=2 complete valid objectives; all operator applications logged',
        'proposal_slots_total':115,'maximum_API_logical_requests':10,'maximum_API_attempts':10*a['model_settings']['api_max_attempts'],
        'maximum_nominal_physical_allocations_s':115*1800,'validator':a['validator'],'objective':a['objective'],
        'model_settings':a['model_settings'],'image_sha256':a['image_sha256'],'catalog_sha256':a['catalog_sha256'],
        'no_cache':True,'pending':'bound proposal consumed, result pending; unbound slot planned only; never fabricate timeout or replace either',
        'best':'minimum J among complete verified cycles only; null otherwise',
        'first_iteration_review':'technical integrity/accounting/own-feedback only, no feasibility threshold; explicit review required',
        'stop':'N=5; cooperative wall exhaustion; infrastructure/integrity failure; initial technical review not PASS',
        'crash':'durable child/response reused; uncertain API never resent; unclosed wall invocation halts for explicit reconciliation',
        'case1_sha256':{str(p.relative_to(ROOT)):sha(p) for p in legacy.offline_plan.CASE1_FILES}}
    sealed(root/'manifest.json',m);(root/'manifest.sha256').write_text(sha(root/'manifest.json')+'\n',encoding='ascii')
    (root/'journal').mkdir();verify(root);return publish(root)


def verify(root):
    root=Path(root).resolve();m=unsealed(root/'manifest.json')
    if m['schema']!=VERSION or sha(root/'manifest.json')!=(root/'manifest.sha256').read_text().strip():raise ValueError('manifest_integrity')
    if m['N']!=5 or m['proposal_slots_total']!=115 or m['code_sha256']!=hashes():raise ValueError('protocol_code_integrity')
    if m['case1_sha256']!={str(p.relative_to(ROOT)):sha(p) for p in legacy.offline_plan.CASE1_FILES}:raise ValueError('Case1_changed')
    if sha(root/'historical_inventory.json')!=m['historical_inventory_sha256'] or unsealed(root/'historical_inventory.json')!=snapshot():raise ValueError('historical_artifacts_changed')
    with scoped():
        for method,a in m['arms'].items():
            arm=root/method
            if sha(arm/'manifest.json')!=a['manifest_sha256'] or sha(arm/'initial_prompt.txt')!=a['initial_prompt_sha256']:raise ValueError('arm_integrity')
            with legacy.bound(method,arm):engine.verified(arm)
            for p in arm.glob('*/proposal_*/summary.json'):engine.verify_seal(p.parent,read(p),arm)
            for intent in arm.glob('generation_*/attempt_*_intent.json'):
                digest=read(intent)['request'].get('SDK_payload_sha256')
                if digest and sha(intent.with_name(intent.name.replace('_intent.json','_payload.json')))!=digest:raise ValueError('SDK_payload_integrity')
            for context_path in arm.glob('generation_*/manifest.json'):
                ctx=read(context_path);d=context_path.parent;g=ctx['generation']
                if ctx['parent_manifest_sha256']!=sha(arm/'manifest.json') or ctx['prompt_sha256']!=sha(d/'prompt.txt') or ctx['feedback_sha256']!=sha(d/'feedback.json'):raise ValueError('generation_context_integrity')
                previous=[r for r in legacy.rows(root,method) if r.get('generation')==g-1] if g else []
                if ctx['previous_rows_sha256']!=legacy.fingerprint(previous):raise ValueError('generation_previous_rows_integrity')
                with legacy.bound(method,arm):
                    expected=engine.model.feedback(previous,2) if g else None
                    if expected!=read(d/'feedback.json') or engine.model.prompt(read(arm/'context/manifest.json'),6,g,expected).encode()!=(d/'prompt.txt').read_bytes():raise ValueError('prompt_feedback_integrity')
            for p in arm.glob('*/proposal_*/proposal.json'):
                record=read(p)
                if (p.parent/'gate.json').exists():unsealed(p.parent/'gate.json')
                if record.get('outcome')=='parsed':
                    if legacy.fingerprint(record['candidate'])!=record['candidate_sha256'] or model.old.previous.legacy.selector.decode(record['selector'])!=record['candidate']:raise ValueError('candidate_integrity')
                    if record.get('raw_artifact_sha256') and sha(p.parent/'raw.json')!=record['raw_artifact_sha256']:raise ValueError('raw_integrity')
                if record.get('raw_response') and sha(p.parent.parent/record['raw_response'])!=record['raw_response_sha256']:raise ValueError('response_integrity')
                if record.get('batch_accounting_sha256') and sha(p.parent.parent/'batch_accounting_v3.json')!=record['batch_accounting_sha256']:raise ValueError('batch_integrity')
    for log in root.rglob('progress.jsonl'):
        if (log.parent/'journal_pending.json').exists():continue # recovered under the writer lock before work
        _,_,last=engine.Journal._prefix(None,log.read_bytes())
        if last!=read(log.parent/'status.json')['last_progress']:raise ValueError('journal_status_integrity')
    log=root/'journal/progress.jsonl'
    if log.exists() and not (log.parent/'journal_pending.json').exists():
        for line in log.read_bytes().splitlines():
            e=json.loads(line)
            if e['kind'] in ('proposal_bound','evaluation_sealed'):
                method,g,i=e['slot'].split('/');d=legacy.slot_dir(root,method,int(g[1:]),int(i[1:]))
                name,key=('proposal.json','proposal_sha256') if e['kind']=='proposal_bound' else ('summary.json','summary_sha256')
                if sha(d/name)!=e[key]:raise ValueError('event_artifact_integrity')
            elif e['kind']=='review_done':
                if sha(root/'review.json')!=e['review_sha256']:raise ValueError('review_integrity')
                for method,digest in unsealed(root/'review.json')['feedback_sha256'].items():
                    if sha(root/f'review_feedback_{method}.json')!=digest:raise ValueError('review_feedback_integrity')
            elif e['kind']=='batch_received':
                d=root/e['method']/f'generation_{e["iteration"]:03d}'
                if sha(d/'api.json')!=e['receipt_sha256'] or sha(d/'batch_accounting_v3.json')!=e['ledger_sha256']:raise ValueError('event_batch_integrity')
    for folder in ('invocations','activities'):
        for p in (root/folder).glob('*/finish.json'):unsealed(p)
    return m


def publish(root):
    root=Path(root);m=unsealed(root/'manifest.json');methods={};apiwall=physwall=0
    for method in METHODS:
        rr=legacy.rows(root,method);api=engine.api_accounting(root/method);bound=list((root/method).glob('*/proposal_*/proposal.json'))
        request_dirs=[d for d in (root/method).glob('generation_*') if (d/'api.json').exists() or list(d.glob('attempt_*_intent.json'))]
        consumed_dirs=([d/f'proposal_{i:03d}' for d in request_dirs for i in range(6)] if method in ('base','rcp') else [p.parent for p in (root/method).glob('*/proposal_*/raw.json')])
        pending=[str(d.relative_to(root)) for d in consumed_dirs if not (d/'summary.json').exists()]
        decoding=[str(d.relative_to(root)) for d in consumed_dirs if not (d/'proposal.json').exists()]
        ranks=sorted((r for r in rr if r.get('complete') and r.get('J') is not None),key=lambda r:r['J'])
        wall=sum(r.get('evaluation_wall_s',0) or 0 for r in rr)
        cats={}
        for row in rr:cats[row['category']]=cats.get(row['category'],0)+1
        methods[method]={'planned':m['arms'][method]['slots'],'proposals_consumed':len(consumed_dirs),'proposals_bound':len(bound),'sealed':len(rr),'pending':pending,'pending_decoding':decoding,
            'unbound':m['arms'][method]['slots']-len(consumed_dirs),'categories':cats,'complete_cycles':len(ranks),'best':ranks[0] if ranks else None,'best_J':ranks[0]['J'] if ranks else None,
            'physical_entries':len(list((root/method).glob('*/proposal_*/physical_entry.json'))),'physical_wall_s':wall,
            'API':api,'API_logical_requests':len(request_dirs),'API_attempts':api['attempts'],'API_wall_s':api['generation_wall_s'],
            'runner_activity_wall_s':sum(unsealed(p)['wall_s'] for p in (root/'activities').glob('*/finish.json') if unsealed(p)['method']==method),
            'raw_algorithm_draws':len(list((root/method).glob('*/proposal_*/raw.json'))),
            'model_entries_received':sum(b.get('returned_count') or 0 for b in api['batches']),
            'model_entries_received_scope':'known returned-count sum; unknown batches counted separately',
            'model_entries_unknown_batches':len(request_dirs)-sum(b.get('returned_count') is not None for b in api['batches']),
            'API_error_reserved_slots':sum(b.get('reserved_slots') or 0 for b in api['batches'] if b['outcome']=='infrastructure_error')}
        methods[method]['overhead_wall_s']=methods[method]['runner_activity_wall_s']-api['generation_wall_s']-wall
        apiwall+=api['generation_wall_s'];physwall+=wall
    starts=list((root/'invocations').glob('*/start.json'));unknown=[str(x.parent.relative_to(root)) for x in starts if not x.with_name('finish.json').exists()]
    wall=sum(unsealed(x.with_name('finish.json'))['wall_s'] for x in starts if x.with_name('finish.json').exists())
    p={'schema':VERSION,'methods':methods,'wall_s':wall,'API_wall_s':apiwall,'physical_wall_s':physwall,
        'unclosed_activities':[str(p.parent.relative_to(root)) for p in (root/'activities').glob('*/start.json') if not p.with_name('finish.json').exists()],
        'overhead_wall_s':None if unknown else wall-apiwall-physwall,
        'shared_overhead_wall_s':None if unknown else wall-sum(v['runner_activity_wall_s'] for v in methods.values()),
        'wall_live_estimate_s':wall+sum(max(0,time.time()-unsealed(x)['started_unix_s']) for x in starts if not x.with_name('finish.json').exists()),'unclosed_invocations':unknown,'wall_limit_s':m['wall_limit_s'],
        'halt':unsealed(root/'halt.json') if (root/'halt.json').exists() else None,
        'review':unsealed(root/'review.json')['status'] if (root/'review.json').exists() else 'NOT_RUN'}
    legacy.atomic_json(root/'progress.json',{'payload':p,'sha256':legacy.fingerprint(p)})
    return p


def terminal_line(root):
    p=publish(root)
    print(json.dumps({'event':'exploratory_progress','methods':{k:{a:v[a] for a in ('proposals_consumed','sealed','physical_entries','complete_cycles','categories')} for k,v in p['methods'].items()},'wall_live_estimate_s':p['wall_live_estimate_s'],'halt':p['halt']}),flush=True)
    return p


@contextmanager
def activity(root,method,g,kind):
    started=time.perf_counter();d=Path(root)/'activities'/str(time.time_ns());d.mkdir(parents=True)
    sealed(d/'start.json',{'method':method,'iteration':g,'kind':kind,'started_unix_s':time.time()})
    try:yield
    finally:sealed(d/'finish.json',{'method':method,'iteration':g,'kind':kind,'wall_s':time.perf_counter()-started})


def bind_algorithm(root,method,g,i):
    d=legacy.slot_dir(root,method,g,i);d.mkdir(parents=True,exist_ok=True)
    if (d/'proposal.json').exists():return read(d/'proposal.json')
    parents=[]
    if method=='ga' and g:
        for p in sorted((Path(root)/method/f'generation_{g-1:03d}').glob('proposal_*/summary.json')):parents.append({**unsealed(p.parent/'raw.json'),'result':read(p)})
    definition=model.old.previous.legacy.selector.model.load_case2_domain_definition()
    if (d/'raw.json').exists():raw=unsealed(d/'raw.json')
    else:
        raw=model.propose(method,7,g,i,g if method=='random' else 10*g+i,parents,definition)
        sealed(d/'raw.json',raw)
    candidate=model.old.previous.legacy.selector.decode(raw['selector'])
    record={'outcome':'parsed','selector':raw['selector'],'candidate':candidate,'candidate_sha256':legacy.fingerprint(candidate),'raw_id':raw['raw_id'],'raw_artifact_sha256':sha(d/'raw.json')}
    legacy.save(d/'candidate_decoded.json',candidate);legacy.save(d/'selector.json',raw['selector']);legacy.save(d/'proposal.json',record)
    return record


def bind_method(root,method,g,clients,sleep_fn,fault):
    arm=root/method
    with legacy.bound(method,arm):
        if method in ('base','rcp'):
            previous=[x for x in legacy.rows(root,method) if x.get('generation')==g-1] if g else []
            d,context=engine.generation_context(arm,g,read(arm/'manifest.json'),previous)
            if read(root/'manifest.json')['payload']['technical_fake_only'] and clients.get(method) is None and not (d/'api.json').exists():raise ValueError('fake_client_required')
            batch=engine.generate(arm,d,context,read(arm/'manifest.json'),clients.get(method),sleep_fn)
            legacy.emit(root,f'batch:{method}:{g}','batch_received',method=method,iteration=g,receipt_sha256=sha(d/'api.json'),ledger_sha256=sha(d/'batch_accounting_v3.json'))
        for i in range(model.BATCHES[method]):
            output=legacy.slot_dir(root,method,g,i)
            if method in ('random','ga'):record=bind_algorithm(root,method,g,i)
            else:output,record=legacy.common.proposal_batch(output.parent,i,batch)
            legacy.emit(root,'bind:'+legacy.slot_key(method,g,i),'proposal_bound',slot=legacy.slot_key(method,g,i),proposal_sha256=sha(output/'proposal.json'))
            if fault:fault('after_binding',legacy.slot_key(method,g,i))
            gate=model.gate(record['selector']) if record['outcome']=='parsed' else {'admitted':False,'category':record['outcome']}
            sealed(output/'gate.json',gate)
            if not gate['admitted'] and not (output/'summary.json').exists():legacy.seal_result(root,method,g,i,record,None,None,fault)
            if (output/'summary.json').exists():legacy.emit(root,'seal:'+legacy.slot_key(method,g,i),'evaluation_sealed',slot=legacy.slot_key(method,g,i),summary_sha256=sha(output/'summary.json'))
        if method in ('base','rcp') and batch['API_terminal_error']:
            sealed(root/'halt.json',{'reason':'API_infrastructure_error','method':method,'generation':g});return False
    return True


def _review(root):
    root=Path(root).resolve();verify(root)
    with scoped():
        engine.Journal(root/'journal').recover()
        if (root/'review.json').exists():return unsealed(root/'review.json')
        missing=[legacy.slot_key(*s) for s in slots(0) if not (legacy.slot_dir(root,*s)/'summary.json').exists()]
        if missing:return {'status':'PENDING','missing':missing}
        evidence={legacy.slot_key(*s):sha(legacy.slot_dir(root,*s)/'summary.json') for s in slots(0)}
        failures=[]
        if (root/'halt.json').exists():failures.append('infrastructure_halt')
        for method in ('base','rcp'):
            with legacy.bound(method,root/method):f=engine.model.feedback([r for r in legacy.rows(root,method) if r['generation']==0],2)
            if len(f['outcomes'])!=6 or any(not o['source_slot'].startswith(method+'/g0/') for o in f['outcomes']):failures.append('own_feedback_integrity')
            sealed(root/f'review_feedback_{method}.json',f)
        decision={'status':'FAIL' if failures else 'PASS','failures':failures,'evidence':evidence,'feedback_sha256':{m:sha(root/f'review_feedback_{m}.json') for m in ('base','rcp')},'criteria':'integrity/accounting/own feedback only; no feasibility threshold'}
        sealed(root/'review.json',decision);legacy.emit(root,'review','review_done',review_sha256=sha(root/'review.json'));return decision


def review(root):
    root=Path(root).resolve();verify(root)
    manager=root/'manager';manager.mkdir(exist_ok=True)
    with engine.Journal(manager)._writer():
        state=publish(root)
        if state['unclosed_invocations'] or state['unclosed_activities']:raise ValueError('unresolved_wall_invocation')
        started=time.perf_counter();d=root/'invocations'/str(time.time_ns());d.mkdir(parents=True)
        sealed(d/'start.json',{'started_unix_s':time.time(),'phase':'review'})
        try:return _review(root)
        finally:
            sealed(d/'finish.json',{'wall_s':time.perf_counter()-started,'phase':'review'});publish(root)


def resume(root,*,execute=False,clients=None,evaluate=None,sleep_fn=time.sleep,fault=None,clock=time.perf_counter):
    began=clock();root=Path(root).resolve();m=verify(root)
    if not execute:raise ValueError('explicit_execute_required')
    if m['technical_fake_only']!=(clients is not None or evaluate is not None):raise ValueError('fake_real_mixing')
    if m['technical_fake_only'] and evaluate is None:raise ValueError('fake_backend_required')
    manager=root/'manager';manager.mkdir(exist_ok=True)
    with engine.Journal(manager)._writer(),scoped():
        engine.Journal(root/'journal').recover();p=publish(root)
        if p['halt']:return p
        if p['unclosed_invocations'] or p['unclosed_activities']:
            sealed(root/'halt.json',{'reason':'unknown_wall_after_process_termination','invocations':p['unclosed_invocations']});return publish(root)
        spent=p['wall_s']
        if spent+clock()-began>=m['wall_limit_s']:return p
        invocation=root/'invocations'/str(time.time_ns());invocation.mkdir(parents=True)
        sealed(invocation/'start.json',{'started_unix_s':time.time()})
        def available():return spent+clock()-began<m['wall_limit_s']
        try:
            for g in range(5):
                if all((legacy.slot_dir(root,*s)/'summary.json').exists() for s in slots(g)):continue
                if g:
                    if not (root/'review.json').exists() or unsealed(root/'review.json')['status']!='PASS':return None
                    evidence=unsealed(root/'review.json')['evidence']
                    if evidence!={legacy.slot_key(*s):sha(legacy.slot_dir(root,*s)/'summary.json') for s in slots(0)}:raise ValueError('review_evidence_changed')
                for method in METHODS:
                    if not available():return None
                    with activity(root,method,g,'binding'):
                        if not bind_method(root,method,g,clients or {},sleep_fn,fault):return None
                    terminal_line(root)
                work=sorted(slots(g),key=lambda s:(s[2],METHODS.index(s[0])))
                for method,gg,i in work:
                    d=legacy.slot_dir(root,method,gg,i)
                    if (d/'summary.json').exists():
                        legacy.emit(root,'seal:'+legacy.slot_key(method,gg,i),'evaluation_sealed',slot=legacy.slot_key(method,gg,i),summary_sha256=sha(d/'summary.json'));continue
                    if not available():return None
                    with activity(root,method,gg,'evaluation'):
                        row=legacy.seal_result(root,method,gg,i,read(d/'proposal.json'),evaluate,None,fault)
                    terminal_line(root)
                    if row is None:return None
                    if row['category']=='infrastructure_error':sealed(root/'halt.json',{'reason':'physical_infrastructure_error','slot':legacy.slot_key(method,gg,i)});return None
                if g==0 and not (root/'review.json').exists():return None
        finally:
            sealed(invocation/'finish.json',{'wall_s':clock()-began,'finished_unix_s':time.time()});terminal_line(root)
    return unsealed(root/'progress.json')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','resume','review-first-iteration'))
    p.add_argument('--root',type=Path,required=True);p.add_argument('--execute',action='store_true');a=p.parse_args()
    if a.mode=='prepare':v=prepare(a.root)
    elif a.mode=='verify':v={'integrity':'PASS','N':verify(a.root)['N']}
    elif a.mode=='status':verify(a.root);v=publish(a.root)
    elif a.mode=='review-first-iteration':v=review(a.root)
    else:v=resume(a.root,execute=a.execute) or unsealed(a.root/'progress.json')
    print(json.dumps(v,indent=2))


if __name__=='__main__':main()
