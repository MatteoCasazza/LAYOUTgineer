"""Explicit s5 infrastructure-stop continuation. No operation on sealed source slots."""
import argparse,copy,hashlib,json,os,shutil,sys,time
from pathlib import Path
from contextlib import contextmanager,ExitStack
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import fixed_sources_five_v1 as old
VERSION='fixed_sources_sealed_API_stop_continuation_v1'
read,sha,sealed,unsealed=old.read,old.sha,old.sealed,old.unsealed

@contextmanager
def integrity_cache():
    # One verification transaction only: reuse bytes hashed through existing hardlinks.
    original=sha;cache={}
    def cached(path):
        s=Path(path).stat();key=(s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns,s.st_ctime_ns)
        if key not in cache:cache[key]=original(path)
        return cache[key]
    with patch.object(old,'sha',cached),patch.object(old.engine,'sha',cached),patch.object(old.legacy,'sha',cached),patch.object(old.history,'sha',cached),patch.dict(globals(),sha=cached):yield


def inventory(root):
    return {p.relative_to(root).as_posix():sha(p) for p in sorted(Path(root).rglob('*')) if p.is_file()}


def readonly_state(root):
    # publish normally updates progress: discard only that monitor write in audit mode.
    def no_write(path,value):
        if Path(path).resolve()!=Path(root).resolve()/'progress.json':raise ValueError('unexpected_audit_write')
    with patch.object(old.legacy,'atomic_json',no_write):return old.publish(root)


def journals(root):
    if list(Path(root).rglob('journal_pending.json')):raise ValueError('unresolved_journal_intent')
    out=[]
    for p in sorted(Path(root).rglob('progress.jsonl')):
        rows,_,last=old.engine.Journal._prefix(None,p.read_bytes())
        if last!=read(p.parent/'status.json')['last_progress']:raise ValueError('journal_status_integrity')
        out.append(dict(path=p.relative_to(root).as_posix(),sha256=sha(p),events=rows,last_progress=last))
    return out


def preview(work,method,g):
    rows=[x for x in old.legacy.rows(work,method) if x.get('generation')==g-1]
    if len(rows)!=6:raise ValueError('previous_six_required')
    with old.scoped(),old.legacy.bound(method,Path(work)/method):
        feedback=old.engine.model.feedback(rows,2)
        text=old.engine.model.prompt(read(Path(work)/method/'context/manifest.json'),6,g,feedback)
    if any(not x['source_slot'].startswith(method+'/g'+str(g-1)+'/') for x in feedback['outcomes']):raise ValueError('feedback_cross_method')
    return dict(method=method,generation=g,seed=7+g,feedback=feedback,prompt=text,
        feedback_sha256=old.legacy.fingerprint(feedback),prompt_sha256=hashlib.sha256(text.encode()).hexdigest())


def audit(source,*,deep=True):
    source=Path(source).resolve()
    if deep:old.verify(source)
    m=unsealed(source/'manifest.json');state=readonly_state(source)
    if state['unclosed_invocations'] or state['unclosed_activities']:raise ValueError('uncertain_source_operation')
    if state['review']!='PASS' or state['halt']!={'generation':2,'method':'base','reason':'API_infrastructure_error'}:raise ValueError('unsupported_source_stop')
    if any(v['pending'] or v['pending_decoding'] for v in state['methods'].values()):raise ValueError('source_pending_requires_separate_recovery')
    d=source/'base/generation_002';api=read(d/'api.json');ctx=read(d/'manifest.json');ledger=unsealed(d/'batch_accounting_v3.json')
    if api['outcome']!='infrastructure_error' or api['reserved_slots']!=6 or not ledger['API_terminal_error']:raise ValueError('API_receipt_contract')
    if list(d.glob('attempt_*_response.json')):raise ValueError('unexpected_response_requires_manual_audit')
    attempts=[]
    for intent in sorted(d.glob('attempt_*_intent.json')):
        prefix=intent.name[:-len('_intent.json')];v=read(intent);error=read(d/(prefix+'_error.json'));payload=d/(prefix+'_payload.json')
        if sha(payload)!=v['request']['SDK_payload_sha256'] or error['error'].get('status_code')!=503:raise ValueError('unconfirmed_or_changed_API_attempt')
        request={k:v for k,v in v['request'].items() if k!='SDK_payload_sha256'}
        attempts.append(dict(attempt=v['attempt'],status=503,wall_s=error['wall_s'],intent_sha256=sha(intent),
            receipt_sha256=sha(d/(prefix+'_error.json')),SDK_payload_sha256=sha(payload),request_sha256=old.legacy.fingerprint(request)))
    if len(attempts)!=m['model_settings']['api_max_attempts'] or len({x['request_sha256'] for x in attempts})!=1:raise ValueError('attempt_count_or_request_mismatch')
    failed=[]
    for i in range(6):
        slot=old.legacy.slot_dir(source,'base',2,i);row=read(slot/'summary.json')
        if row['category']!='infrastructure_error' or not row['proposal_consumed'] or row['physics_executed'] or (slot/'physical_entry.json').exists() or any(row.get(k) is not None for k in ('M','A','J')):raise ValueError('sealed_error_slot_contract')
        failed.append(dict(slot=row['slot_id'],summary_sha256=sha(slot/'summary.json'),physics_executed=False))
    pending=[]
    for g in range(5):
        for method,gg,i in old.slots(g):
            slot=old.legacy.slot_dir(source,method,gg,i)
            if not (slot/'summary.json').exists():
                if (slot/'proposal.json').exists():raise ValueError('bound_pending_not_authorized')
                pending.append(old.legacy.slot_key(method,gg,i))
    if state['raw_slots_consumed_total']!=79 or len(pending)!=36:raise ValueError('source_79_plus_36_required')
    return dict(version=VERSION,source_root=str(source),manifest_sha256=sha(source/'manifest.json'),
        halt_sha256=sha(source/'halt.json'),review_sha256=sha(source/'review.json'),
        failed_context=ctx,request_sha256=attempts[0]['request_sha256'],attempts=attempts,
        API_receipt_sha256=sha(d/'api.json'),API_wall_s=api['wall_s'],backoff_s=api['telemetry']['backoff_seconds'],
        selectors_received=0,failed_slots=failed,journals=journals(source),state=state,pending_slots=pending,
        SDK_schema_ordering=[dict(attempt=i,ordering={k:v for k,v in read(d/('attempt_'+str(i).zfill(3)+'_payload.json'))['config']['responseSchema']['properties']['candidates']['items'].items() if k in ('propertyOrdering','property_ordering')}) for i in range(len(attempts))],
        request_hash_scope='canonical recorded request metadata; SDK payload hashes are exact captured adapter arguments, not a claimed HTTP wire capture',
        remaining_wall_s=m['wall_limit_s']-state['wall_s'],
        next_generations=dict(base=3,rcp=1),preview={m:preview(source,m,g) for m,g in (('base',3),('rcp',1))},
        recovery_preexisting=False,recovery_rule='Skip sealed Base g2 forever; continue only original unbound slots, Base g3/g4 and RCP g1..g4. No retry, replacement or new proposal for g2.')


def isolated_copy(source,dest,files):
    # Large objects already have many links in source. Copy each inode once,
    # then link ONLY within the new root; never share writable storage with source.
    copies={};physical_bytes=0;links=0
    for rel in files:
        if rel=='halt.json':continue
        src=source/rel;out=dest/rel;out.parent.mkdir(parents=True,exist_ok=True)
        st=src.stat();key=(st.st_dev,st.st_ino)
        if 'objects' in src.parts and key in copies:os.link(copies[key],out);links+=1
        else:
            shutil.copy2(src,out);physical_bytes+=st.st_size
            if 'objects' in src.parts:copies[key]=out
        if os.path.samefile(src,out):raise ValueError('source_storage_alias_forbidden')
    return dict(copied_bytes=physical_bytes,internal_links=links,source_hardlinks=0)


def put(path,value):
    if path.exists():
        if unsealed(path)!=value:raise ValueError('immutable_recovery_conflict')
    else:sealed(path,value)


def prepare(source,root):
    started=time.perf_counter();source,root=Path(source).resolve(),Path(root).resolve()
    if root.exists() or root==source or source in root.parents or root in source.parents:raise ValueError('fresh_separate_root_required')
    old.legacy.common.base.check_branch()
    with integrity_cache():
        evidence=audit(source);files=inventory(source)
        root.mkdir(parents=True);put(root/'source_inventory.json',files);put(root/'audit.json',evidence)
        work=root/'work';work.mkdir();storage=isolated_copy(source,work,files)
        for rel,h in files.items():
            if rel!='halt.json' and sha(work/rel)!=h:raise ValueError('copy_integrity:'+rel)
        if inventory(source)!=files:raise ValueError('source_changed_during_copy')
        shutil.copy2(source/'halt.json',root/'source_halt.json')
        for method,v in evidence['preview'].items():
            put(root/('expected_'+method+'_feedback.json'),v['feedback'])
            (root/('expected_'+method+'_prompt.txt')).write_bytes(v['prompt'].encode())
        m=dict(schema=VERSION,source_root=str(source),work_root='work',source_manifest_sha256=evidence['manifest_sha256'],
            source_inventory_sha256=sha(root/'source_inventory.json'),audit_sha256=sha(root/'audit.json'),source_halt_sha256=sha(root/'source_halt.json'),
            code_sha256=sha(Path(__file__)),source_consumed=79,new_proposal_slots_max=36,total_planned=115,
            sealed_g2_errors_preserved=True,repeat_failed_generation=False,API_recovery_calls_performed=0,
            allowed_methods=['base','rcp'],allowed_generations=dict(base=[3,4],rcp=[1,2,3,4]),
            original_review='PASS; retained with exact first23 evidence hashes',
            wall_policy='Unchanged 72h cooperative cumulative measured runner wall, past plus new. Not reset or hard deadline; preparation/audit measured separately.',
            past_wall_s=evidence['state']['wall_s'],past_API_wall_s=evidence['state']['API_wall_s'],
            past_physical_wall_s=evidence['state']['physical_wall_s'],past_overhead_wall_s=evidence['state']['overhead_wall_s'],
            budgets_s=[120,600,1800],planning_seed=7,feedback='unchanged own immediately previous generation; g2 infra errors are not geometry/IK outcomes',
            max_new_logical_API_requests=6,max_new_API_attempts=30,max_new_nominal_physical_s=64800,
            stop='N5 / original cumulative cooperative wall / any new infrastructure or uncertain operation; no automatic second recovery',
            storage=storage,prepare_wall_s=time.perf_counter()-started,
            inherited_dynamic_names=['progress.json','progress.jsonl','status.json','results.json','journal_writer.lock'])
        put(root/'manifest.json',m);(root/'manifest.sha256').write_text(sha(root/'manifest.json')+'\n')
        verify(root);return publish(root)


def verify(root):
    root=Path(root).resolve();m=unsealed(root/'manifest.json');files=unsealed(root/'source_inventory.json');work=root/'work'
    if m['schema']!=VERSION or sha(root/'manifest.json')!=(root/'manifest.sha256').read_text().strip():raise ValueError('recovery_manifest_integrity')
    for key,p in (('code_sha256',Path(__file__)),('source_inventory_sha256',root/'source_inventory.json'),('audit_sha256',root/'audit.json'),('source_halt_sha256',root/'source_halt.json')):
        if sha(p)!=m[key]:raise ValueError('recovery_provenance_integrity:'+key)
    source=Path(m['source_root'])
    if inventory(source)!=files:raise ValueError('source_changed')
    for rel,h in files.items():
        if rel=='halt.json':continue
        p=work/rel
        if p.name=='progress.jsonl':
            size=(source/rel).stat().st_size
            with p.open('rb') as f:prefix=f.read(size)
            if hashlib.sha256(prefix).hexdigest()!=h:raise ValueError('imported_journal_prefix_changed')
        elif p.name not in m['inherited_dynamic_names']:
            if sha(p)!=h:raise ValueError('imported_seal_changed:'+rel)
    old.verify(work);journals(work)
    a=unsealed(root/'audit.json')
    for method,v in a['preview'].items():
        if unsealed(root/('expected_'+method+'_feedback.json'))!=v['feedback'] or (root/('expected_'+method+'_prompt.txt')).read_bytes()!=v['prompt'].encode():raise ValueError('next_prompt_integrity')
    return m


def publish(root):
    root=Path(root).resolve();m=unsealed(root/'manifest.json');a=unsealed(root/'audit.json');state=readonly_state(root/'work');before=a['state']
    new=dict(proposals_consumed=state['raw_slots_consumed_total']-79,
        wall_s=state['wall_s']-m['past_wall_s'],API_wall_s=state['API_wall_s']-m['past_API_wall_s'],
        physical_wall_s=state['physical_wall_s']-m['past_physical_wall_s'],
        overhead_wall_s=state['overhead_wall_s']-m['past_overhead_wall_s'])
    new['methods']={}
    for method,v in state['methods'].items():
        b=before['methods'][method]
        new['methods'][method]={k:v[k]-b[k] for k in ('proposals_consumed','sealed','physical_entries','API_attempts','API_logical_requests','API_wall_s','physical_wall_s','complete_cycles')}
        new['methods'][method]['API_tokens']={k:v['API']['tokens'].get(k,0)-b['API']['tokens'].get(k,0) for k in set(v['API']['tokens'])|set(b['API']['tokens'])}
    out=dict(schema=VERSION,source_consumed=79,original_errors_preserved=6,new=new,cumulative=state,
        preparation_wall_s=m['prepare_wall_s'],remaining_wall_s=state['wall_limit_s']-state['wall_s'],
        new_billed_USD=None,API_cost_scope='tokens/receipts separated from inherited costs; provider billing unknown')
    old.legacy.atomic_json(root/'progress.json',dict(payload=out,sha256=old.legacy.fingerprint(out)))
    return out


def resume(root,method,*,execute=False,clients=None,evaluate=None,sleep_fn=time.sleep,fault=None,clock=time.perf_counter):
    root=Path(root).resolve()
    with integrity_cache():
        m=verify(root)
        if method not in m['allowed_methods']:raise ValueError('only_pending_VLM_methods')
        try:
            return old.resume(root/'work',method=method,phase='remaining',execute=execute,
                clients=clients,evaluate=evaluate,sleep_fn=sleep_fn,fault=fault,clock=clock)
        finally:
            verify(root);publish(root)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=('prepare','verify','status','resume'));p.add_argument('--source',type=Path,default=ROOT/'results/case2/s5')
    p.add_argument('--root',type=Path,default=ROOT/'results/case2/s5c1');p.add_argument('--method',choices=('base','rcp'));p.add_argument('--execute',action='store_true');args=p.parse_args()
    with integrity_cache():
        if args.mode=='prepare':value=prepare(args.source,args.root)
        elif args.mode=='verify':m=verify(args.root);value=dict(integrity='PASS',source_consumed=m['source_consumed'],pending_planned=m['new_proposal_slots_max'])
        elif args.mode=='status':verify(args.root);value=publish(args.root)
        else:
            resume(args.root,args.method,execute=args.execute);value=unsealed(args.root/'progress.json')
    if 'cumulative' in value:
        value=dict(source_consumed=value['source_consumed'],new=value['new'],remaining_wall_s=value['remaining_wall_s'],
            methods={k:{f:v[f] for f in ('proposals_consumed','sealed','unbound','categories','best_J')} for k,v in value['cumulative']['methods'].items()},halt=value['cumulative']['halt'])
    print(json.dumps(value,indent=2))

if __name__=='__main__':main()
