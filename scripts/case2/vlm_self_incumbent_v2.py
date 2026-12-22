"""Independent five-iteration Base/RCP v2; preparation is offline only."""
from thesis.proposers.rcp_resources import source_reference_hash
import argparse,copy,csv,difflib,hashlib,json,math,sys,time
from datetime import datetime
from pathlib import Path
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import fixed_sources_five_v1 as old
import continue_fixed_sources_stop_v1 as frozen
from thesis.experiments import vlm_self_incumbent_v2 as model
read,sha,put,unseal=old.read,old.sha,old.sealed,old.unsealed
VERSION=model.VERSION;METHODS=model.METHODS;BASE_PATHS=tuple(old.hashes())
HISTORY=ROOT/'results/case2/s5c1/work';SEED=107;N=5


def hashes():
    return {p:source_reference_hash(p,ROOT,sha) for p in list(BASE_PATHS)+[Path(__file__).relative_to(ROOT).as_posix(),Path(model.__file__).relative_to(ROOT).as_posix()]}


def snapshot():return {n:frozen.inventory(ROOT/'results/case2'/n) for n in ('s5','s5c1')}


def immutable(path,value):
    if path.exists():
        if unseal(path)!=value:raise ValueError('immutable_v2_conflict:'+str(path))
    else:put(path,value)


def saved_proof(root,method,row):
    root=Path(root).resolve();arm=root/method;output=old.legacy.slot_dir(root,method,row['generation'],row['index'])
    source=output/'summary.json'
    if read(source)!=row and any(read(source).get(k)!=row.get(k) for k in ('slot_id','candidate_sha256','genotype_sha256','M','A','J','complete','continuous_replay_PASS')):raise ValueError('source_row_integrity')
    record=read(output/'proposal.json')
    if record.get('genotype')!=row.get('genotype') or record.get('candidate_sha256')!=row.get('candidate_sha256'):raise ValueError('source_candidate_binding')
    pins={str(source.resolve()):sha(source),str((output/'proposal.json').resolve()):sha(output/'proposal.json')}
    result=dict(complete_replay_PASS=False,candidate_sha256=row.get('candidate_sha256'),parking_handoff=None,provenance=pins,source_summary_sha256=sha(source))
    if not row.get('evaluation_root'):return result
    child=(arm/row['evaluation_root']).resolve()
    if not child.is_relative_to(arm.resolve()):raise ValueError('foreign_evaluation_root')
    paths=sorted(child.glob('0000_*/compact_*.json'))
    if not paths:return result
    compact=paths[-1];meta=unseal(compact)['metadata'];pins[str(compact)]=sha(compact)
    actual=meta.get('input_candidate_sha256') or old.legacy.fingerprint(meta.get('input_candidate',meta.get('candidate')))
    if actual!=row['candidate_sha256']:raise ValueError('proof_candidate_integrity')
    result.update(complete_replay_PASS=meta.get('evaluation_status')=='pass' and (meta.get('continuous_replay') or {}).get('status')=='pass' and meta['continuous_replay'].get('scene_count')==1,
        **{k:meta.get(k) for k in ('M','A','J')})
    if row.get('complete'):
        area=old.engine.pilot.model.area(record['candidate']['layout'])['area_m2']
        if not math.isclose(area,row['A'],rel_tol=0,abs_tol=1e-12):raise ValueError('proof_area_integrity')
    cps=sorted(child.glob('0000_*/checkpoint_v2/manifest.json'))
    if cps:
        cp=cps[-1];c=unseal(cp);pins[str(cp)]=sha(cp);actions=c['history_summary']['actions']
        if row.get('complete') and not math.isclose(sum(a['duration_s'] for a in actions),row['M'],rel_tol=0,abs_tol=1e-8):raise ValueError('checkpoint_clock_integrity')
        parks=[a for a in actions if a['kind']=='parking' and a['status']=='pass'];handoffs=[a for a in parks if a.get('handoff')]
        records=[dict(action=a['id'],handoff=bool(a.get('handoff')),duration_simulated_s=a['duration_s'],measured_cost=copy.deepcopy(a.get('cost'))) for a in parks]
        result['parking_handoff']=dict(scope='full_verified_cycle' if row.get('complete') else 'verified_prefix_only',
            parking_count=len(parks),handoff_count=len(handoffs),parking_duration_simulated_s=sum(a['duration_s'] for a in parks),
            handoff_duration_simulated_s=sum(a['duration_s'] for a in handoffs),actions=records,
            interpretation='Handoff is a subset of parking; never add the two totals. Costs are saved measurements, not predicted feasibility or J for an incomplete.')
    return result


@contextmanager
def bound(root,method):
    root=Path(root)
    factory=lambda method,extract=None:model.Protocol(method,extract,history=old.legacy.rows(root,method),proof=lambda row:saved_proof(root,method,row))
    adapter=SimpleNamespace(**{k:v for k,v in vars(old.model).items() if not k.startswith('__')});adapter.Protocol=factory;adapter.__file__=model.__file__
    with old.scoped(),patch.object(old.legacy,'model',adapter),patch.object(old.legacy,'code_hashes',hashes),patch.object(old.engine,'generation_context',generation_context),patch.object(old,'terminal_line',terminal_line):
        with old.legacy.bound(method,root/method) as protocol:yield protocol


def generation_context(arm,g,manifest,previous):
    arm=Path(arm);root=arm.parent;method=arm.name;d=arm/f'generation_{g:03d}';d.mkdir(exist_ok=True)
    prior=old.engine.model.feedback(previous,2) if g else old.engine.model.feedback([],2)
    text=old.engine.model.prompt(read(arm/'context/manifest.json'),6,g,prior)
    old.legacy.save(d/'feedback.json',prior)
    proofs={r['slot_id']:saved_proof(root,method,r)['provenance'] for r in old.legacy.rows(root,method) if r['generation']<g and r.get('physics_executed')}
    old.legacy.save(d/'feedback_provenance.json',proofs)
    if (d/'prompt.txt').exists():
        if (d/'prompt.txt').read_bytes()!=text.encode():raise ValueError('frozen_v2_prompt_changed')
    else:(d/'prompt.txt').write_bytes(text.encode())
    baseline_feedback=old.model.Protocol(method).feedback(previous,2) if g else None
    baseline=old.model.Protocol(method).prompt(read(arm/'context/manifest.json'),6,g,baseline_feedback)
    reference=d/'v1_comparison_prompt.txt';diffpath=d/'v1_to_v2_prompt.diff'
    diff=''.join(difflib.unified_diff(baseline.splitlines(keepends=True),text.splitlines(keepends=True),fromfile='v1_same_own_context',tofile='v2_actual_request_prompt'))
    for path,content in ((reference,baseline.encode()),(diffpath,diff.encode())):
        if path.exists():
            if path.read_bytes()!=content:raise ValueError('frozen_prompt_diff_changed')
        else:path.write_bytes(content)
    earlier=[r for r in old.legacy.rows(root,method) if r['generation']<g]
    ctx=dict(schema='case2_vlm_generation_v1',generation=g,parent_manifest_sha256=sha(arm/'manifest.json'),prompt_sha256=sha(d/'prompt.txt'),feedback_sha256=sha(d/'feedback.json'),image_sha256=manifest['image_sha256'],seed=manifest['config']['generation_seed']+g,count=6,previous_rows_sha256=old.legacy.fingerprint(previous),cumulative_rows_sha256=old.legacy.fingerprint(earlier),v1_comparison_sha256=sha(reference),prompt_diff_sha256=sha(diffpath),feedback_provenance_sha256=sha(d/'feedback_provenance.json'))
    old.legacy.save(d/'manifest.json',ctx);return d,ctx


def audit(root):
    root=Path(root);root.mkdir(parents=True,exist_ok=True);rows=[];diffs={};details=[]
    for method in METHODS:
        past=[]
        for g in range(N):
            d=HISTORY/method/f'generation_{g:03d}';f=read(d/'feedback.json');text=(d/'prompt.txt').read_bytes()
            previous=[r for r in past if r['generation']==g-1];full=[r for r in past if r.get('complete') and r.get('continuous_replay_PASS')]
            incumbent=min(full,key=lambda r:r['J']) if full else None;best=f.get('best') if f else None
            if f!= (old.model.Protocol(method).feedback(previous,2) if g else None):raise ValueError('archived_feedback_mismatch')
            if old.model.Protocol(method).prompt(read(HISTORY/method/'context/manifest.json'),6,g,f).encode()!=text:raise ValueError('archived_prompt_mismatch')
            attempts=[]
            for p in sorted(d.glob('attempt_*_payload.json')):
                payload=read(p);actual=next(x['text'] for x in payload['contents'] if 'text' in x)
                if actual.encode()!=text:raise ValueError('actual_payload_prompt_mismatch')
                attempts.append(dict(path=str(p),sha256=sha(p),seed=payload['config']['seed']))
            if not attempts:raise ValueError('no_actual_request_payload')
            selector=best.get('selector') if best else None
            item=dict(method=method,generation=g,seed=7+g,feedback_best=best.get('slot_id') if best else None,best_genes=len(selector.get('genes',[])) if selector else 0,best_order=selector.get('order_id') if selector else None,cumulative_best=incumbent['slot_id'] if incumbent else None,cumulative_best_visible=any(o.get('candidate_sha256')==incumbent['candidate_sha256'] for o in (f or {}).get('outcomes',[])) if incumbent else False,
                previous_selectors_21=sum(len((o.get('selector') or {}).get('genes',[]))==21 for o in (f or {}).get('outcomes',[])),API_outcome=read(d/'api.json')['outcome'],attempts=len(attempts),prompt_sha256=sha(d/'prompt.txt'),feedback_sha256=sha(d/'feedback.json'))
            rows.append(item);details.append(dict(**item,requests=attempts,best_selector=selector,own_cumulative_sha256=incumbent.get('candidate_sha256') if incumbent else None))
            # Counterfactual migration diff only, never a prepared future request or imported history.
            protocol=model.Protocol(method,history=past,proof=lambda r,m=method:saved_proof(HISTORY,m,r))
            nf=protocol.feedback(previous,2) if g else protocol.feedback([],2)
            new=protocol.prompt(read(HISTORY/method/'context/manifest.json'),6,g,nf).encode()
            prefix=f'{method}_g{g}';(root/(prefix+'_v1.txt')).write_bytes(text);(root/(prefix+'_v2.txt')).write_bytes(new)
            diff=''.join(difflib.unified_diff(text.decode().splitlines(keepends=True),new.decode().splitlines(keepends=True),fromfile=prefix+'_v1.txt',tofile=prefix+'_v2.txt'))
            (root/(prefix+'.diff')).write_text(diff,encoding='utf-8');diffs[prefix]=dict(v1=sha(root/(prefix+'_v1.txt')),v2=sha(root/(prefix+'_v2.txt')),diff=sha(root/(prefix+'.diff')))
            past += old.legacy.rows(HISTORY,method)[g*6:g*6+6]
    immutable(root/'actual_prompt_audit.json',dict(rows=details,migration_diffs=diffs,scope='READ-ONLY migration audit, historic layouts only here; these prompts are NOT campaign inputs'))
    with (root/'actual_prompt_audit.csv').open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,list(rows[0]));w.writeheader();w.writerows(rows)
    return rows


def prepare(root,*,technical=False):
    root=Path(root).resolve();old.legacy.common.base.check_branch()
    if root.exists():raise ValueError('fresh_v2_root_required')
    protected=snapshot();root.mkdir(parents=True);(root/'journal').mkdir();immutable(root/'protected_inventory.json',protected);arms={}
    for method in METHODS:
        with bound(root,method):
            child=old.engine.prepare(root/method,old.legacy.common.base.IMAGE/'scene.png',old.legacy.common.base.IMAGE/'manifest.json',batch_size=6,generations=N,seed=SEED)
            new=old.engine.model.prompt(read(root/method/'context/manifest.json'),6,0,None)
        oldtext=old.model.Protocol(method).prompt(read(root/method/'context/manifest.json'),6,0,None)
        (root/method/'initial_prompt.txt').write_bytes(new.encode());(root/method/'initial_v1.txt').write_bytes(oldtext.encode())
        (root/method/'initial_prompt.diff').write_text(''.join(difflib.unified_diff(oldtext.splitlines(keepends=True),new.splitlines(keepends=True),fromfile='v1_initial',tofile='v2_initial')),encoding='utf-8')
        arms[method]=dict(slots=30,manifest_sha256=sha(root/method/'manifest.json'),initial_prompt_sha256=sha(root/method/'initial_prompt.txt'),initial_v1_sha256=sha(root/method/'initial_v1.txt'),initial_diff_sha256=sha(root/method/'initial_prompt.diff'))
    m=dict(schema=VERSION,N=N,arms=arms,planned_slots=60,generation_seeds=list(range(SEED,SEED+N)),planning_seed=7,technical_fake_only=technical,code_sha256=hashes(),protected_inventory_sha256=sha(root/'protected_inventory.json'),
        decoder=old.model.decoder.contract(),budget_s=[120,600,1800],model_settings=child['model_settings'],image_sha256=child['image_sha256'],catalog_sha256=child['catalog_sha256'],response_schema_sha256=child['response_schema_sha256'],validator=child['validator'],preflight=child['reachability_preflight'],objective=child['objective'],evaluator='HandoffCase2Evaluator',wall_limit_s=144000,
        max_physical_evaluations=60,max_nominal_physical_s=108000,max_logical_API_requests=10,max_API_attempts=50,max_configured_HTTP_and_backoff_s=11250,
        wall_policy='40h cooperative measured resume wall, checked before new batch/evaluation; current operation can overrun. Idle/preparation/standalone audit/verify/status excluded. Not a rigid deadline.',
        order='Base g0 then RCP g0, offline technical review, Base g1..g4 then RCP g1..g4. Separate method commands, same seeds per generation, own outcomes only.',
        feedback='previous six own outcomes plus verified cumulative own complete incumbent; no nominal, GA, diagnostics or historic campaign data. Null incumbent until complete replay PASS. Previous selectors already present, not added again.',
        RCP_difference='Only fixed prompt block RCP; identical formatter/instructions/settings. Real refinements also contain different own-method observed data, inherently not byte-identical feedback.',
        scoring='J only complete continuous replay PASS; primary comparison by iteration N=5, secondary by consumed proposals and measured cumulative active wall. No imputed J or extrapolated best.',
        baseline_master_sha256={n:sha(ROOT/'results/case2'/n/'manifest.json') for n in ('s5','s5c1')},baseline='s5 + s5c1 provenance, historical unpaired reference only; independent generation seeds107..111 versus7..11, no causal attribution from one run.',
        accounting='every reserved slot consumes even invalid/duplicate/API error/missing; overflow separately archived, no repair/replacement/cache. One cold evaluation per admitted proposal.',
        API_policy='unchanged adapter: at most5 confirmed-transient attempts per logical request, HTTP/server180s, SDK1, backoff15/30/60/120. No retry400 or unknown delivery. Terminal API or physical infrastructure failure halts; sealed slots never reopened.',
        stop='N=5 or cooperative wall or infrastructure/integrity error; pending stays pending. No automatic continuation or historical retry.',
        seeded_layout=None,historical_results_imported=False,checkpoint_imported=False,trajectory_imported=False,first_iteration_review='12 sealed, journals/hash/ledger/counts and own cumulative feedback; no feasibility threshold',billed_USD=None)
    immutable(root/'manifest.json',m);(root/'manifest.sha256').write_text(sha(root/'manifest.json')+'\n')
    verify(root);return publish(root)


def verify(root):
    root=Path(root).resolve();m=unseal(root/'manifest.json')
    if m['schema']!=VERSION or sha(root/'manifest.json')!=(root/'manifest.sha256').read_text().strip() or m['code_sha256']!=hashes():raise ValueError('v2_manifest_code_integrity')
    if sha(root/'protected_inventory.json')!=m['protected_inventory_sha256'] or snapshot()!=unseal(root/'protected_inventory.json'):raise ValueError('historical_roots_changed')
    for method,am in m['arms'].items():
        arm=root/method
        for field,name in (('manifest_sha256','manifest.json'),('initial_prompt_sha256','initial_prompt.txt'),('initial_v1_sha256','initial_v1.txt'),('initial_diff_sha256','initial_prompt.diff')):
            if sha(arm/name)!=am[field]:raise ValueError('arm_input_integrity')
        with bound(root,method):
            child=old.engine.verified(arm)
            if child['config']['generation_seed']!=SEED or child['config']['generations']!=N:raise ValueError('seed_or_count_changed')
            rr=old.legacy.rows(root,method)
            for p in arm.glob('generation_*/proposal_*/summary.json'):old.engine.verify_seal(p.parent,read(p),arm)
            for p in arm.glob('generation_*/proposal_*/proposal.json'):
                r=read(p)
                if r.get('construction_sha256'):
                    d=unseal(p.parent/'constructive_decode.json')
                    if sha(p.parent/'constructive_decode.json')!=r['construction_sha256'] or d['raw']!=r['genotype'] or d.get('candidate')!=r.get('candidate'):raise ValueError('candidate_decode_integrity')
                if r.get('candidate_sha256') and old.legacy.fingerprint(r['candidate'])!=r['candidate_sha256']:raise ValueError('candidate_hash_integrity')
                if r.get('raw_response') and sha(p.parent.parent/r['raw_response'])!=r['raw_response_sha256']:raise ValueError('raw_response_integrity')
            for ctx_path in arm.glob('generation_*/manifest.json'):
                ctx=read(ctx_path);g=ctx['generation'];d=ctx_path.parent;previous=[r for r in rr if r['generation']==g-1] if g else []
                f=old.engine.model.feedback(previous,2) if g else old.engine.model.feedback([],2)
                expected=old.engine.model.prompt(read(arm/'context/manifest.json'),6,g,f).encode()
                if sha(d/'v1_comparison_prompt.txt')!=ctx['v1_comparison_sha256'] or sha(d/'v1_to_v2_prompt.diff')!=ctx['prompt_diff_sha256']:raise ValueError('prompt_diff_integrity')
                if sha(d/'feedback_provenance.json')!=ctx['feedback_provenance_sha256']:raise ValueError('feedback_provenance_integrity')
                for pins in read(d/'feedback_provenance.json').values():
                    for p,h in pins.items():
                        if not Path(p).resolve().is_relative_to(arm.resolve()) or sha(Path(p))!=h:raise ValueError('foreign_or_changed_feedback_proof')
                if read(d/'feedback.json')!=f or (d/'prompt.txt').read_bytes()!=expected or sha(d/'feedback.json')!=ctx['feedback_sha256'] or sha(d/'prompt.txt')!=ctx['prompt_sha256'] or ctx['seed']!=SEED+g or ctx['parent_manifest_sha256']!=sha(arm/'manifest.json') or ctx['previous_rows_sha256']!=old.legacy.fingerprint(previous) or ctx['cumulative_rows_sha256']!=old.legacy.fingerprint([r for r in rr if r['generation']<g]):raise ValueError('cumulative_prompt_integrity')
            for p in arm.glob('generation_*/attempt_*_intent.json'):
                req=read(p)['request'];h=req.get('SDK_payload_sha256')
                if h and sha(p.with_name(p.name.replace('_intent.json','_payload.json')))!=h:raise ValueError('request_payload_integrity')
            for p in arm.glob('generation_*/batch_accounting_v3.json'):
                batch=unseal(p)
                if len(batch['ledger']['slots'])!=6 or batch['API_receipt_sha256']!=sha(p.parent/'api.json'):raise ValueError('six_slot_ledger_integrity')
    for p in root.rglob('progress.jsonl'):
        if p.with_name('journal_pending.json').exists():raise ValueError('explicit_recovery_required')
        _,_,last=old.engine.Journal._prefix(None,p.read_bytes())
        if last!=read(p.with_name('status.json'))['last_progress']:raise ValueError('journal_integrity')
    for p in (root/'journal').glob('progress.jsonl'):
        for line in p.read_bytes().splitlines():
            e=json.loads(line)
            if e['kind'] in ('proposal_bound','evaluation_sealed'):
                method,g,i=e['slot'].split('/');d=old.legacy.slot_dir(root,method,int(g[1:]),int(i[1:]));name,key=('proposal.json','proposal_sha256') if e['kind']=='proposal_bound' else ('summary.json','summary_sha256')
                if sha(d/name)!=e[key]:raise ValueError('journal_artifact_binding')
    return m


def publish(root):
    root=Path(root);m=unseal(root/'manifest.json');methods={};iterations=[]
    for method in METHODS:
        rr=old.legacy.rows(root,method);api=old.engine.api_accounting(root/method);events=[]
        bound=list((root/method).glob('generation_*/proposal_*/proposal.json'));dirs=[d for d in (root/method).glob('generation_*') if (d/'api.json').exists() or list(d.glob('attempt_*_intent.json'))]
        full=[r for r in rr if r.get('complete') and r.get('continuous_replay_PASS')];best=min(full,key=lambda r:r['J']) if full else None
        for g in range(N):
            rows=[r for r in rr if r['generation']==g];past=[r for r in full if r['generation']<=g];b=min(past,key=lambda r:r['J']) if past else None
            consumed=6 if any(d.name==f'generation_{g:03d}' for d in dirs) else 0
            iterations.append(dict(method=method,iteration=g,proposals_consumed=consumed,sealed=len(rows),iteration_complete=len(rows)==6,physical_entries=sum((p.parent/'physical_entry.json').exists() for p in bound if p.parent.parent.name==f'generation_{g:03d}'),complete=len([r for r in rows if r.get('complete')]),API_wall_s=read(root/method/f'generation_{g:03d}'/'api.json').get('wall_s') if (root/method/f'generation_{g:03d}'/'api.json').exists() else 0.,best_J=b['J'] if b else None,categories={k:sum(r['category']==k for r in rows) for k in {r['category'] for r in rows}},physical_wall_s=sum(r.get('evaluation_wall_s') or 0 for r in rows)))
        methods[method]=dict(planned=30,consumed=6*len(dirs),bound=len(bound),sealed=len(rr),pending=6*len(dirs)-len(rr),unconsumed=30-6*len(dirs),physical_entries=len(list((root/method).glob('generation_*/proposal_*/physical_entry.json'))),complete=len(full),best_J=best['J'] if best else None,best={k:best[k] for k in ('slot_id','candidate_sha256','M','A','J')} if best else None,API=api,physical_wall_s=sum(r.get('evaluation_wall_s') or 0 for r in rr),distinct_genotypes=len({r.get('genotype_sha256') for r in rr if r.get('genotype_sha256')}),rows=rr)
    starts=list((root/'invocations').glob('*/start.json'));unknown=[str(p.parent) for p in starts if not p.with_name('finish.json').exists()];wall=sum(unseal(p.with_name('finish.json'))['wall_s'] for p in starts if p.with_name('finish.json').exists())
    state=dict(schema=VERSION,methods=methods,planned=60,consumed=sum(x['consumed'] for x in methods.values()),sealed=sum(x['sealed'] for x in methods.values()),iterations=iterations,wall_s=wall,API_wall_s=sum(x['API']['generation_wall_s'] for x in methods.values()),physical_wall_s=sum(x['physical_wall_s'] for x in methods.values()),unclosed_invocations=unknown,wall_limit_s=m['wall_limit_s'],halt=unseal(root/'halt.json') if (root/'halt.json').exists() else None,review=unseal(root/'review.json')['status'] if (root/'review.json').exists() else 'NOT_RUN',billed_USD=None)
    for method,item in methods.items():
        item['runner_wall_s']=sum(unseal(p.with_name('finish.json'))['wall_s'] for p in starts if p.with_name('finish.json').exists() and unseal(p)['method']==method)
        item['overhead_wall_s']=None if unknown else item['runner_wall_s']-item['API']['generation_wall_s']-item['physical_wall_s']
    state['overflow_slots_consumed']=sum(len(unseal(p)['slots']) for p in root.glob('*/generation_*/overflow_slots.json'))
    state['overhead_wall_s']=None if unknown else wall-state['API_wall_s']-state['physical_wall_s'];old.legacy.atomic_json(root/'progress.json',dict(payload=state,sha256=old.legacy.fingerprint(state)))
    events=secondary_curves(root)
    for iteration in iterations:
        ee=[e for e in events if e['method']==iteration['method'] and e.get('slot','') and e['slot'].startswith(iteration['method']+'/g'+str(iteration['iteration'])+'/') and e['runner_wall_s'] is not None]
        iteration['cumulative_runner_wall_s']=max((e['runner_wall_s'] for e in ee),default=None) if iteration['iteration_complete'] else None
    # Primary iteration CSV. Raw journal timestamps remain available for secondary curves.
    with (root/'iterations.csv').open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,list(iterations[0]));w.writeheader();w.writerows({k:json.dumps(v) if isinstance(v,dict) else v for k,v in r.items()} for r in iterations)
    secondary_curves(root)
    old.legacy.atomic_json(root/'progress.json',dict(payload=state,sha256=old.legacy.fingerprint(state)))
    return state


def secondary_curves(root):
    root=Path(root);events=[];log=root/'journal/progress.jsonl';counters={m:0 for m in METHODS};best={m:None for m in METHODS}
    invocations=[]
    for p in (root/'invocations').glob('*/start.json'):
        if not p.with_name('finish.json').exists():continue
        a,b=unseal(p),unseal(p.with_name('finish.json'));invocations.append((a,b))
    invocations.sort(key=lambda x:x[0]['started_unix_s'])
    def wall_at(method,utc):
        t=datetime.fromisoformat(utc).timestamp();spent=0.
        for a,b in invocations:
            if a['method']!=method:continue
            if t>b['finished_unix_s']:spent+=b['wall_s'];continue
            if a['started_unix_s']<=t<=b['finished_unix_s']:
                prefix=max(0.,b['wall_s']-(b['finished_unix_s']-a['started_unix_s']))
                return spent+min(b['wall_s'],prefix+max(0.,t-a['started_unix_s']))
        return None # running/unclosed invocation: no fabricated exact wall
    for method in METHODS:events.append(dict(method=method,consumed=0,runner_wall_s=0.,best_J=None,event='start',slot=None,API_error_slots=0))
    if log.exists():
        for raw in log.read_bytes().splitlines():
            e=json.loads(raw);method=e.get('method') or (e.get('slot') or '').split('/')[0]
            if method not in METHODS:continue
            extra=0
            if e['kind']=='batch_received':
                counters[method]+=6;receipt=read(root/method/f'generation_{e["iteration"]:03d}'/'api.json');extra=6 if receipt['outcome']=='infrastructure_error' else 0
            elif e['kind']=='evaluation_sealed':
                _,g,i=e['slot'].split('/');row=read(old.legacy.slot_dir(root,method,int(g[1:]),int(i[1:]))/'summary.json')
                if row.get('complete') and row.get('continuous_replay_PASS') and (best[method] is None or row['J']<best[method]):best[method]=row['J']
            else:continue
            events.append(dict(method=method,consumed=counters[method],runner_wall_s=wall_at(method,e['utc']),best_J=best[method],event=e['kind'],slot=e.get('slot'),API_error_slots=extra))
    with (root/'secondary_curves.csv').open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,list(events[0]));writer.writeheader();writer.writerows(events)
    return events


def terminal_line(root,slot=None):
    p=publish(root);value=dict(event='VLM_v2_progress',consumed=p['consumed'],sealed=p['sealed'],wall_s=p['wall_s'],methods={k:{a:v[a] for a in ('consumed','sealed','complete','best_J')} for k,v in p['methods'].items()})
    if slot:
        method,g,i=slot;path=old.legacy.slot_dir(root,*slot)/'summary.json';row=read(path) if path.exists() else {};value.update(method=method,generation=g,index=i,category=row.get('category'),first_stop=row.get('diagnostic_first_stop'),slot_wall_s=row.get('evaluation_wall_s'))
    print(json.dumps(value),flush=True);return p


def review(root):
    verify(root);root=Path(root);missing=[old.legacy.slot_key(m,0,i) for m in METHODS for i in range(6) if not (old.legacy.slot_dir(root,m,0,i)/'summary.json').exists()]
    if missing:return dict(status='PENDING',missing=missing)
    evidence={str(p.relative_to(root)):sha(p) for m in METHODS for p in (root/m/'generation_000').glob('proposal_*/summary.json')}
    value=dict(status='PASS' if not (root/'halt.json').exists() else 'FAIL',evidence=evidence,criteria='integrity/accounting/own incumbent and six-slot batch, no feasibility threshold')
    immutable(root/'review.json',value);return value


def resume(root,*,method,phase='first',execute=False,clients=None,evaluate=None,sleep_fn=time.sleep,fault=None,clock=time.perf_counter):
    started=clock();root=Path(root).resolve();m=unseal(root/'manifest.json')
    if method not in METHODS or phase not in ('first','remaining') or not execute:raise ValueError('explicit_method_phase_execute_required')
    if m['technical_fake_only']!=(clients is not None or evaluate is not None):raise ValueError('fake_real_mixing')
    manager=root/'manager';manager.mkdir(exist_ok=True)
    with old.engine.Journal(manager)._writer(),frozen.integrity_cache():
        for pending in root.rglob('journal_pending.json'):old.engine.Journal(pending.parent).recover()
        verify(root);state=publish(root)
        if state['halt']:return state
        if state['unclosed_invocations']:
            immutable(root/'halt.json',dict(reason='uncertain_operation_no_automatic_resend',invocations=state['unclosed_invocations']));return publish(root)
        if phase=='remaining' and (not (root/'review.json').exists() or unseal(root/'review.json')['status']!='PASS'):raise ValueError('first_iteration_review_required')
        spent=state['wall_s'];inv=root/'invocations'/str(time.time_ns());inv.mkdir(parents=True);immutable(inv/'start.json',dict(started_unix_s=time.time(),method=method,phase=phase))
        def available():return spent+clock()-started<m['wall_limit_s']
        try:
            for g in (range(1) if phase=='first' else range(1,N)):
                if g and len([r for r in old.legacy.rows(root,method) if r['generation']==g-1])!=6:raise ValueError('previous_generation_not_sealed')
                if not available():return None
                with bound(root,method):
                    if not old.bind_method(root,method,g,clients or {},sleep_fn,fault):return None
                    for i in range(6):
                        output=old.legacy.slot_dir(root,method,g,i)
                        if (output/'summary.json').exists():
                            old.legacy.emit(root,'seal:'+old.legacy.slot_key(method,g,i),'evaluation_sealed',slot=old.legacy.slot_key(method,g,i),summary_sha256=sha(output/'summary.json'));continue
                        if not available():return None
                        if m['technical_fake_only'] and evaluate is None:raise ValueError('fake_backend_required')
                        row=old.legacy.seal_result(root,method,g,i,read(output/'proposal.json'),evaluate,None,fault)
                        terminal_line(root,(method,g,i))
                        if row is None:return None
                        if row['category']=='infrastructure_error':immutable(root/'halt.json',dict(reason='physical_infrastructure_error',slot=old.legacy.slot_key(method,g,i)));return None
        finally:
            immutable(inv/'finish.json',dict(method=method,phase=phase,wall_s=clock()-started,finished_unix_s=time.time()));publish(root)
    return publish(root)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','review','audit','resume'));p.add_argument('--root',type=Path,default=ROOT/'results/case2/sv2');p.add_argument('--method',choices=METHODS);p.add_argument('--phase',choices=('first','remaining'),default='first');p.add_argument('--execute',action='store_true');a=p.parse_args()
    with frozen.integrity_cache():
        if a.mode=='prepare':value=prepare(a.root)
        elif a.mode=='audit':value=audit(a.root)
        elif a.mode=='verify':verify(a.root);value=dict(integrity='PASS')
        elif a.mode=='review':value=review(a.root)
        elif a.mode=='status':verify(a.root);value=publish(a.root)
        else:value=resume(a.root,method=a.method,phase=a.phase,execute=a.execute) or unseal(a.root/'progress.json')
    if isinstance(value,dict) and 'methods' in value:value={**{k:v for k,v in value.items() if k not in ('methods','iterations')},'methods':{m:{k:v for k,v in x.items() if k!='rows'} for m,x in value['methods'].items()}}
    print(json.dumps(value,indent=2))

if __name__=='__main__':main()
