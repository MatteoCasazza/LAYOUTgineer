"""WF20 FAST scientific branch: Random/GA only, frozen source, no VLM calls.
Original proposal/decoder/physical functions and collision fix are reused.
Full source audit only at snapshot admission and finalization. Never imports
new results into the source root. Experimental native execution is opt-in.
"""
import argparse,ast,contextlib,copy,csv,hashlib,inspect,json,math,os,shutil,subprocess,sys,time
from pathlib import Path
from unittest.mock import patch
BOOT=time.perf_counter()
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import wf20_post_native_fault_v1 as post
s=post.s;old=post.old
VERSION='WF20_fast_scientific_v1';METHODS=('random','ga');ALL=('random','ga','base','rcp')
PIN='30e682e5492a8974b3ead52ce60dcacfa887da31135a318ef178ab7a7370b5f1'
if s.sha(post.__file__)!=PIN:raise RuntimeError('post_fault_pin_changed')

def atomic(path,value):old.atomic_json(Path(path),dict(payload=value,sha256=s.digest(value)))
def load(path):return s.sealed(Path(path))
def publish(path,value):s.publish(Path(path),value)
def paths(root):return sorted(Path(root).glob('*/generation_*/slot_*/summary.json'))
def rowfile(root,m,g,i):return Path(root)/'records'/m/f'generation_{g:03d}'/f'slot_{i:03d}.json'
def aid(m,g,i):return f'{m[0]}{g:02d}s{i}'
def family(source):return ROOT/'logs/case2/wf20_overnight_v1_locks'/(hashlib.sha256(str(Path(source).resolve()).lower().encode()).hexdigest()+'.lock')
def claimpath(snapshot):
    logical=snapshot['revisions']['native'].get('benchmark_logical_root',snapshot['source'])
    return ROOT/'logs/case2/wf20_fast_scientific_claims_v1'/(s.digest([logical,snapshot['manifest_sha256']])+'.json')
def signature():
    import pybullet
    return {str(Path(p).resolve()):s.sha(p) for p in (__file__,post.__file__,post.correction.__file__,pybullet.__file__)}

def capture(source):
    source=Path(source).resolve()
    with post.readonly():post.verify(source);state=post.status(source)
    if any(state.get(k) for k in ('halt','storage_pause','unknown_invocations')) or state['consumed']!=state['sealed']:raise ValueError('source_not_consolidated')
    if state['wall_s']>=432000:raise ValueError('global_wall_exhausted')
    if state.get('post_fault_revision',{}).get('state')!='ready_with_one_censored_infrastructure_slot':raise ValueError('source_post_fault_review_required')
    if not state.get('review') or state['review'].get('review')!='PASS':raise ValueError('first_iteration_review_required')
    api=state.get('API_state')
    if api and api['state']!='paused_api':raise ValueError('finish_durable_API_processing_first')
    for start in source.glob('*/generation_*/api_sessions/session_*/start.json'):
        if not start.with_name('finish.json').exists() or load(start.with_name('finish.json'))['outcome'] not in ('paused_api','response_received'):raise ValueError('uncertain_API_session')
    pp=paths(source);refs={p.relative_to(source).as_posix():s.sha(p) for p in pp};rows={m:[load(p) for p in pp if p.relative_to(source).parts[0]==m] for m in ALL}
    for m,rr in rows.items():
        if [(r['generation'],r['index']) for r in rr]!=[(n//4,n%4) for n in range(len(rr))]:raise ValueError('noncontiguous_source_history')
    for p in [source/'manifest.json',source/'p4/manifest.json',source/'ncr1/manifest.json',source/'journal/progress.jsonl',source/'journal/status.json',*source.glob('invocations/*/*.json')]:refs[p.relative_to(source).as_posix()]=s.sha(p)
    manifest=load(source/'manifest.json')
    return dict(source=str(source),manifest=manifest,manifest_sha256=s.sha(source/'manifest.json'),rows=rows,state=state,refs=refs,
        revisions=dict(post_fault=load(source/'p4/manifest.json'),native=load(source/'ncr1/manifest.json')))

def source_unchanged(snapshot):
    root=Path(snapshot['source'])
    if set(p.relative_to(root).as_posix() for p in paths(root))!={k for k in snapshot['refs'] if k.endswith('/summary.json')}:raise ValueError('source_namespace_changed')
    for rel,h in snapshot['refs'].items():
        if s.sha(root/rel)!=h:raise ValueError('source_changed:'+rel)
    if set(p.relative_to(root).as_posix() for p in root.glob('invocations/*/*.json'))!={k for k in snapshot['refs'] if k.startswith('invocations/')}:raise ValueError('source_accounting_changed')

def prepare(source,root,*,execute=False,stopped=False,started=None):
    source=Path(source).resolve();root=Path(root).resolve();tick=started or time.perf_counter()
    if not execute or not stopped:raise ValueError('explicit_prepare_and_stopped_source_required')
    if root==source or source in root.parents or root in source.parents:raise ValueError('separate_root_required')
    if (root/'fast_manifest.json').exists():
        if load(root/'fast_manifest.json')['source']!=str(source):raise ValueError('source_identity_changed')
        with post.lock(family(source)):return status(root)
    if root.exists():raise ValueError('partial_prepare_requires_review')
    with post.lock(family(source)):
        snapshot=capture(source);source_unchanged(snapshot)
        owner=dict(root=str(root),source=str(source),manifest_sha256=snapshot['manifest_sha256'])
        claim=claimpath(snapshot);claim.parent.mkdir(parents=True,exist_ok=True)
        if claim.exists():
            if load(claim)!=owner:raise ValueError('campaign_already_forked')
        else:
            try:
                with claim.open('xb') as stream:stream.write(s.encode(dict(payload=owner,sha256=s.digest(owner))));stream.flush();os.fsync(stream.fileno())
            except FileExistsError:raise ValueError('campaign_already_forked') from None
        root.mkdir(parents=True);(root/'journal').mkdir();publish(root/'snapshot.json',snapshot)
        assets=root/'assets';assets.mkdir()
        for rel,h in snapshot['manifest']['artifact_sha256'].items():
            a=s.inside(source,rel);b=s.inside(assets,rel);b.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(a,b)
            if s.sha(b)!=h:raise ValueError('asset_copy_changed')
        publish(assets/'manifest.json',snapshot['manifest'])
        manifest=dict(version=VERSION,source=str(source),snapshot_sha256=s.sha(root/'snapshot.json'),claim=str(claim),owner=owner,
            code_sha256=signature(),wall_limit_s=432000,source_wall_s=snapshot['state']['wall_s'],planned=320,
            source_counts={m:len(snapshot['rows'][m]) for m in ALL},methods=list(METHODS),checkpoint_resume=False,
            methodology='Original physics/seed/fix; persistent isolated physical worker; original native writes retained during evaluation. New compact terminal retention, all checkpoint references kept. New command wall includes startup/maintenance; historical accounting unchanged.')
        source_unchanged(snapshot)
        publish(root/'runs/admission/finish.json',dict(wall_s=time.perf_counter()-tick,scope='Full source admission and thin snapshot creation'))
        publish(root/'fast_manifest.json',manifest)
    return status(root)

def open_root(root,*,check_source=True):
    root=Path(root).resolve();m=load(root/'fast_manifest.json')
    if m['version']!=VERSION or signature()!=m['code_sha256']:raise ValueError('fast_code_changed')
    if s.sha(root/'snapshot.json')!=m['snapshot_sha256'] or load(m['claim'])!=m['owner'] or m['owner']['root']!=str(root):raise ValueError('snapshot_or_owner_changed')
    snap=load(root/'snapshot.json')
    if check_source:source_unchanged(snap)
    history=copy.deepcopy(snap['rows']);records=[];reserved={}
    for p in root.glob('attempts/*.json'):
        a=load(p);method=a['method'];g=a['generation'];i=a['index']
        if method not in METHODS or not 0<=g<20 or not 0<=i<4 or 4*g+i<len(history[method]) or p.name!=aid(method,g,i)+'.json' or a['slot_id']!=f'{method}/g{g}/s{i}' or a['snapshot_sha256']!=m['snapshot_sha256']:raise ValueError('attempt_binding')
        reserved[a['slot_id']]=a
    for method in METHODS:
        for p in sorted((root/'records'/method).glob('generation_*/slot_*.json')):
            record=load(p);row=record['row'];n=len(history[method])
            if record['work']!=(Path('work')/aid(method,row['generation'],row['index'])).as_posix():raise ValueError('work_identity')
            if record['snapshot_sha256']!=m['snapshot_sha256'] or (row['method'],row['generation'],row['index'])!=(method,n//4,n%4):raise ValueError('new_record_prefix_or_binding')
            if row['slot_id'] not in reserved:raise ValueError('sealed_record_missing_reservation')
            history[method].append(row);records.append((p,record))
    return m,snap,history,records

def bookkeeping(root,records,expected_counts):
    root=Path(root);expected={r['row']['slot_id']:s.sha(p) for p,r in records};path=root/'journal/progress.jsonl'
    if (root/'journal/journal_pending.json').exists():return True
    raw=path.read_bytes() if path.exists() else b''
    _,_,last=old.Journal._prefix(None,raw)
    if last is not None and s.read(root/'journal/status.json')['last_progress']!=last:raise ValueError('fast_journal_status')
    events=[json.loads(line) for line in raw.splitlines()];seen={}
    for event in events:
        if event['kind']=='fast_slot_sealed':
            key=event['slot_id']
            if key in seen or expected.get(key)!=event['record_sha256']:raise ValueError('fast_journal_record_binding')
            seen[key]=event['record_sha256']
    cp=root/'checkpoint.json'
    counts=None
    if cp.exists():
        try:counts=load(cp)['counts']
        except (ValueError,KeyError):return True
    return set(seen)!=set(expected) or (bool(records) and counts!=expected_counts)


def status(root,*,_opened=None):
    root=Path(root).resolve();m,snap,h,records=_opened or open_root(root)
    unknown=[str(p.parent) for p in root.glob('runs/*/start.json') if not p.with_name('finish.json').exists()]
    reserved=list(root.glob('attempts/*.json'));sealed={r['row']['slot_id'] for _,r in records}
    pending=[load(p)['slot_id'] for p in reserved if load(p)['slot_id'] not in sealed]
    maintenance=[r['row']['slot_id'] for _,r in records if not (root/r['work']/'retention_done.json').exists()]
    verification=load(root/'final_verification.json') if (root/'final_verification.json').exists() else {}
    verified=verification.get('status')=='PASS' and verification.get('snapshot_sha256')==m['snapshot_sha256'] and verification.get('source_reverified') is True and verification.get('new_records_sha256')=={str(p.relative_to(root)):s.sha(p) for p,_ in records}
    return dict(version=VERSION,final_audit_verified=verified,counts={k:len(v) for k,v in h.items()},remaining={k:80-len(h[k]) for k in METHODS},
        consumed=len(sum(snap['rows'].values(),[]))+len(reserved),sealed=sum(len(v) for v in h.values()),pending=pending,
        maintenance_pending=maintenance,bookkeeping_pending=bookkeeping(root,records,{k:len(v) for k,v in h.items()}),unknown_runs=unknown,halt=load(root/'halt.json') if (root/'halt.json').exists() else None,wall_s=m['source_wall_s']+sum(load(p)['wall_s'] for p in root.glob('runs/*/finish.json')),
        scope_complete=all(len(h[k])==80 for k in METHODS),campaign_complete=sum(len(v) for v in h.values())==320)

@contextlib.contextmanager
def science_scope():
    with post.base.scope(),post.campaign.identity(),post.campaign.api.scope():yield

def proposal(manifest,history,method,g,i):
    parents=[dict(raw_id=r['slot_id'],generation=r['generation'],genotype=r['genotype'],result=r) for r in history[method] if r['generation']==g-1]
    return old.ga.propose('ga',old.SEED,g,i,f'ga/g{g}/s{i}',parents,config=old.ga.Config(**manifest['GA_config'])) if method=='ga' else old.ga.common.propose('random',old.SEED,g,i,4*g+i,[])

def decode(raw,method):
    genotype=raw['genotype'];decoded=old.model.strict.common.decoder.decode(genotype,method,raw['raw_id'])
    return dict(decoded=decoded,genotype=genotype,genotype_sha256=old.fp(genotype),candidate=decoded.get('candidate'),candidate_sha256=decoded.get('candidate_sha256'),admitted=decoded['admitted'],category=old.model.strict.decoded_category(decoded),reason=decoded.get('failure'))

def row_builder(history):
    tree=ast.parse(inspect.getsource(old.seal_slot));body=tree.body[0].body
    stop=next(i for i,n in enumerate(body) if isinstance(n,ast.Expr) and isinstance(n.value,ast.Call) and isinstance(n.value.func,ast.Name) and n.value.func.id=='put')
    tree.body[0].body=body[:stop]+[ast.Return(ast.Name(id='row',ctx=ast.Load()))]
    ns=dict(old.__dict__,rows=lambda root,method:history[method]);exec(compile(ast.fix_missing_locations(tree),__file__,'exec'),ns)
    return ns['seal_slot']

def workspace(root,method,g,i):
    work=Path(root)/'work'/aid(method,g,i)
    if work.exists():raise ValueError('existing_workspace_requires_review')
    for asset in (Path(root)/'assets').rglob('*'):
        if asset.is_file():
            dest=work/asset.relative_to(Path(root)/'assets');dest.parent.mkdir(parents=True,exist_ok=True)
            try:os.link(asset,dest)
            except OSError:shutil.copy2(asset,dest)
    slot=old.directory(work,method,g,i);slot.mkdir(parents=True);(work/'journal').mkdir()
    return work,slot

class Worker:
    def __init__(self,root):
        self.root=Path(root);self.proc=subprocess.Popen([sys.executable,'-B',__file__,'_worker','--root',str(root),'--execute'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        atomic(self.root/'worker_process.json',dict(pid=self.proc.pid,parent_pid=os.getpid(),started_unix_s=time.time()))
        self.current_work=None;self.tail=[]
        self._read('ready')
    def _read(self,event):
        while True:
            line=self.proc.stdout.readline(65536)
            if not line:raise RuntimeError('native_worker_exit:'+str(self.proc.wait()))
            if not line.startswith('WF20_FAST\t'):
                self.tail=(self.tail+[line[-2048:]])[-32:]
            if line.startswith('WF20_FAST\t'):
                value=json.loads(line.split('\t',1)[1])
                if value.get('event')==event:return value
    def evaluate(self,work,method,g,i):
        self.current_work=Path(work)
        self.proc.stdin.write(json.dumps(dict(work=str(work),method=method,g=g,i=i))+'\n');self.proc.stdin.flush()
        result=self._read('result');self.current_work=None
        if not result['ok']:raise RuntimeError('physical_worker_error:'+result['error'])
        return load(work/'physical_result.json')
    def close(self):
        if self.proc.poll() is None:
            if self.current_work is not None:(self.current_work/'CANCEL').write_text('operator stop')
            self.proc.stdin.close()
            for line in iter(lambda:self.proc.stdout.readline(65536),''):self.tail=(self.tail+[line[-2048:]])[-32:]
            self.proc.wait()

def physical_worker(root):
    root=Path(root).resolve();fast=load(root/'fast_manifest.json')
    print('\nWF20_FAST\t'+json.dumps(dict(event='ready')),flush=True)
    for line in sys.stdin:
        request=json.loads(line);work=Path(request['work']).resolve();method=request['method'];g=request['g'];i=request['i']
        if root not in work.parents or method not in METHODS or not 0<=g<20 or not 0<=i<4:raise ValueError('worker_scope')
        if 4*g+i<fast['source_counts'][method] or (method,g,i)==('random',3,0) or work!=root/'work'/aid(method,g,i):raise ValueError('historical_or_censored_slot_forbidden')
        reservation=load(root/'attempts'/(aid(method,g,i)+'.json'))
        if reservation['snapshot_sha256']!=fast['snapshot_sha256'] or reservation['slot_id']!=f'{method}/g{g}/s{i}':raise ValueError('worker_reservation')
        if (work/'worker_started.json').exists():raise ValueError('physical_retry_forbidden')
        publish(work/'worker_started.json',dict(slot_id=reservation['slot_id'],started_unix_s=time.time()))
        try:
            with science_scope(),old.physical.source.previous.prior.previous.frozen.integrity_cache():
                manifest=load(work/'manifest.json')
                if manifest['technical_fake_only']:raise ValueError('technical_fixture_physics_forbidden')
                old.verify_runtime(work,manifest)
                slot=old.directory(work,method,g,i);encoding=load(slot/'encoding.json');guard=s.Guard(work,s.Policy(**manifest['storage']['policy']))
                guard.check('evaluation');collector=post.correction.Collector();original_atomic=old.pilot.store._atomic;original_put=old.pilot.store._put
                def atomic_checked(path,data,*args,**kwargs):guard.check('volumetric_write',len(data));return original_atomic(path,data,*args,**kwargs)
                def blob_checked(path,value):guard.check('volumetric_write',len(old.pilot.store._encode(value)));return original_put(path,value)
                with open(os.devnull,'w') as quiet:
                    log=post.Log(work/'native.log',quiet)
                    try:
                        with contextlib.redirect_stdout(log),contextlib.redirect_stderr(log),post.correction.scope(collector),patch.object(old.pilot.store,'_atomic',atomic_checked),patch.object(old.pilot.store,'_put',blob_checked):
                            result=old.physical_once(work,method,g,i,encoding['candidate'])
                    finally:log.close()
                receipt=dict(collector.receipt(),candidate_sha256=encoding['candidate_sha256'],execution_revision=VERSION)
                post.correction.validate_receipt(receipt,encoding['candidate_sha256'])
                publish(work/'collision_revision_receipt.json',receipt);publish(work/'physical_result.json',result)
            output=dict(event='result',ok=True)
        except Exception as error:output=dict(event='result',ok=False,error=type(error).__name__)
        print('\nWF20_FAST\t'+json.dumps(output),flush=True)


def retain(work,method,g,i,*,fault=None):
    """Original numerical projection, batch deletion only after terminal commit.
    ALL native checkpoint headers and referenced objects remain at original paths.
    This is a new retention protocol; it is not an original pruned.json receipt.
    """
    from thesis.experiments import wf20_maintenance_optimized_v1 as retention
    from thesis.experiments.wf20_compact_verify_v2 import verify_record
    work=Path(work);slot=old.directory(work,method,g,i);pack=work/'compact_storage'/slot.relative_to(work)
    if not (pack/'commit.json').exists():
        row=load(slot/'summary.json');proof=old.proof(work,row) if row['complete'] else None
        with retention.journal_cache():retention.build(work,slot,proof=proof)
    record=verify_record(load(pack/'record.json'));manifest=load(pack/'manifest.json');commit=load(pack/'commit.json')
    if s.sha(pack/'record.json')!=commit['record_sha256'] or s.sha(pack/'manifest.json')!=commit['manifest_sha256']:raise ValueError('compact_commit_changed')
    protected=set();objects={e['path']:e for e in manifest['objects']}
    for header in (slot/'evaluation').rglob('manifest.json'):
        value=s.read(header)
        if value.get('schema')=='case2_cycle_boundary_checkpoint_v2':
            p=value['payload']
            if s.digest(p)!=value['sha256'] or p['identity']['input_candidate_sha256']!=record['row']['candidate_sha256']:raise ValueError('checkpoint_binding')
            for ref in [*p['evidence'],*([p['metadata']] if p.get('metadata') else [])]:
                path=header.parent/'objects'/(ref['sha256']+'.json');rel=path.relative_to(slot).as_posix()
                if rel not in objects or objects[rel]['sha256']!=ref['sha256'] or objects[rel]['bytes']!=ref['bytes']:raise ValueError('checkpoint_reference')
                protected.add(rel)
    protected.update(rel for rel in objects if 'checkpoint_v2' in Path(rel).parts or 'boundaries' in Path(rel).parts)
    intent=dict(manifest_sha256=s.sha(pack/'manifest.json'),remove=[e for rel,e in objects.items() if rel not in protected],keep=sorted(protected))
    if not (work/'retention_intent.json').exists():
        retention.verify_pack(work,slot,check_objects=True)
    with retention.journal_cache():retention.eligible(work,slot)
    critical=[work/'manifest.json',slot/'summary.json',work/'journal/progress.jsonl',work/'journal/status.json']
    original={p:s.sha(p) for p in critical}
    publish(work/'retention_intent.json',intent)
    for e in intent['remove']:
        path=s.inside(slot,e['path'])
        if path.exists():
            stat=path.stat()
            if (stat.st_dev,stat.st_ino,stat.st_size,stat.st_mtime_ns)!=tuple(e[k] for k in ('device','inode','bytes','mtime_ns')) or s.sha(path)!=e['sha256']:raise ValueError('object_changed_before_cleanup')
            if fault:fault('before_unlink')
            path.unlink()
            if fault:fault('after_unlink')
    for rel,h in manifest['retained_sha256'].items():
        if s.sha(s.inside(slot,rel))!=h:raise ValueError('retained_artifact_changed')
    for rel in protected:
        if s.sha(s.inside(slot,rel))!=objects[rel]['sha256']:raise ValueError('checkpoint_changed')
    actual={p.relative_to(slot).as_posix() for p in slot.rglob('*') if p.is_file() and 'objects' in p.relative_to(slot).parts}
    if actual!=protected:raise ValueError('unexpected_object_namespace')
    if any(s.sha(p)!=h for p,h in original.items()):raise ValueError('terminal_binding_changed_during_cleanup')
    publish(work/'retention_done.json',dict(intent_sha256=s.sha(work/'retention_intent.json'),checkpoint_objects=len(protected),removed=len(intent['remove'])))
    return record


def run(root,method,*,through=19,max_hours=10,execute=False,worker_factory=Worker,started=None,fault=None):
    root=Path(root).resolve()
    if not execute or method not in METHODS or not 0<=through<20 or not math.isfinite(max_hours) or max_hours<=0:raise ValueError('explicit_valid_fast_execution_required')
    tick=started or time.perf_counter();worker=None;folder=None
    # New branch + source family locks are nonblocking. NEVER wait on an active VLM runner.
    with post.lock(root/'fast.lock'):
        m,snap,history,records=open_root(root,check_source=False)
        with post.lock(family(snap['source'])):
            source_unchanged(snap)
            state=status(root,_opened=(m,snap,history,records))
            if state['halt'] or state['unknown_runs'] or state['pending'] or state['maintenance_pending'] or state['bookkeeping_pending']:raise ValueError('uncertain_or_unfinalized_work_requires_review')
            admission_s=time.perf_counter()-tick
            folder=root/'runs'/str(time.time_ns());publish(folder/'start.json',dict(method=method,started_unix_s=time.time()))
            def available():return m['source_wall_s']+sum(load(p)['wall_s'] for p in root.glob('runs/*/finish.json'))+time.perf_counter()-tick<432000
            try:
                with science_scope(),old.physical.source.previous.prior.previous.frozen.integrity_cache():
                    build=row_builder(history);journal=old.Journal(root/'journal')
                    for n in range(len(history[method]),4*(through+1)):
                        if not available() or time.perf_counter()-tick>=max_hours*3600:break
                        g,i=divmod(n,4);slot_started=time.perf_counter();timing={}
                        t=time.perf_counter();old.verify_runtime(root/'assets',snap['manifest']);timing['runtime_check_s']=time.perf_counter()-t
                        s.Guard(root,s.Policy(**snap['manifest']['storage']['policy'])).check('evaluation')
                        if not available():break
                        publish(root/'attempts'/(aid(method,g,i)+'.json'),dict(slot_id=f'{method}/g{g}/s{i}',method=method,generation=g,index=i,snapshot_sha256=m['snapshot_sha256']))
                        work,slot=workspace(root,method,g,i)
                        t=time.perf_counter();raw=proposal(snap['manifest'],history,method,g,i);old.put(slot/'raw.json',raw);timing['proposal_s']=time.perf_counter()-t
                        old.put(slot/'encoding_started.json',dict(raw_sha256=s.sha(slot/'raw.json')))
                        t=time.perf_counter();encoded=decode(raw,method);old.put(slot/'encoding.json',encoded);timing['decode_s']=time.perf_counter()-t
                        result={};t=time.perf_counter()
                        if encoded['admitted']:
                            if not available():raise ValueError('global_wall_exhausted_before_physics')
                            if worker is None:worker=worker_factory(root)
                            if not available():raise ValueError('global_wall_exhausted_before_dispatch')
                            result=worker.evaluate(work,method,g,i)
                        timing['physical_process_s']=time.perf_counter()-t
                        if fault:fault('after_physical')
                        # Durable native result precedes scientific hashing/materialization.
                        t=time.perf_counter();row=build(work,method,g,i,encoded,result,slot_started)
                        row.update(execution_revision=VERSION,collision_check_revision=post.correction.VERSION)
                        old.put(slot/'summary.json',row)
                        post.old.Journal(work/'journal').write('slot_sealed',method=method,generation=g,index=i,summary_sha256=s.sha(slot/'summary.json'))
                        publish(work/'invocations/terminal/start.json',dict(method=method))
                        publish(work/'invocations/terminal/finish.json',dict(wall_s=time.perf_counter()-slot_started,scope='Overlapping local eligibility receipt; NOT added to global fast accounting'))
                        timing['scientific_write_s']=time.perf_counter()-t
                        record=dict(version=VERSION,row=row,raw=raw,encoding=encoded,work=work.relative_to(root).as_posix(),snapshot_sha256=m['snapshot_sha256'],timing=timing,
                            collision_receipt_sha256=s.sha(work/'collision_revision_receipt.json') if encoded['admitted'] else None,
                            planning_seed=7,generation_seed=snap['manifest']['generation_seeds'][g],source_kind='FAST_scientific_branch')
                        publish(rowfile(root,method,g,i),record)
                        if fault:fault('after_record')
                        t=time.perf_counter();retain(work,method,g,i);timing['maintenance_s']=time.perf_counter()-t
                        publish(work/'timing.json',dict(timing,slot_total_s=time.perf_counter()-slot_started))
                        journal.write('fast_slot_sealed',slot_id=row['slot_id'],record_sha256=s.sha(rowfile(root,method,g,i)))
                        history[method].append(row);atomic(root/'checkpoint.json',dict(counts={k:len(v) for k,v in history.items()},last_slot=row['slot_id']))
                        print(json.dumps(dict(event='fast_slot_sealed',method=method,generation=g,index=i,category=row['category'],J=row['J'],timing=timing)),flush=True)
                        if row['category']=='infrastructure_error':raise ValueError('infrastructure_outcome_requires_review')
            except BaseException as error:
                atomic(root/'halt.json',dict(reason=type(error).__name__,slot_id=f'{method}/g{g}/s{i}' if 'g' in locals() else None,physical_outcome='unknown_unless_terminal_record_exists',automatic_retry=False,worker_exit=worker.proc.poll() if worker is not None and hasattr(worker,'proc') else None))
                raise
            finally:
                try:
                    if worker is not None:worker.close()
                finally:publish(folder/'finish.json',dict(wall_s=time.perf_counter()-tick,load_and_admission_s=admission_s,scope='Entire FAST invocation, including startup, worker, persistence and retention; not summed with slot/native scopes'))
    return status(root)


def finalize(root,*,execute=False,full_source=True,started=None):
    root=Path(root).resolve();tick=started or time.perf_counter()
    if not execute:raise ValueError('explicit_finalization_required')
    with post.lock(root/'fast.lock'):
        m,snap,h,records=open_root(root,check_source=False)
        with post.lock(family(snap['source'])):
            source_unchanged(snap)
            st=status(root,_opened=(m,snap,h,records))
            if st['unknown_runs'] or st['pending']:raise ValueError('unknown_run_or_attempt_requires_review_no_retry')
            folder=root/'runs'/('final_'+str(time.time_ns()));publish(folder/'start.json',dict(method='final_audit',started_unix_s=time.time()))
            atomic(root/'final_verification.json',dict(status='IN_PROGRESS',source_reverified=False))
            try:
                with science_scope():
                    replay=copy.deepcopy(snap['rows'])
                    for _,record in records:
                        row=record['row'];method=row['method'];g=row['generation'];i=row['index'];work=s.inside(root,record['work'])
                        if proposal(snap['manifest'],replay,method,g,i)!=record['raw']:raise ValueError('proposal_replay_mismatch')
                        if row['genotype']!=record['raw']['genotype'] or row['genotype_sha256']!=s.digest(row['genotype']):raise ValueError('genotype_binding')
                        native=retain(work,method,g,i)
                        if native['row']!=row:raise ValueError('record_projection_binding')
                        if record['encoding']['admitted']:
                            if s.sha(work/'collision_revision_receipt.json')!=record['collision_receipt_sha256']:raise ValueError('collision_receipt_changed')
                            post.correction.validate_receipt(load(work/'collision_revision_receipt.json'),record['encoding']['candidate_sha256'])
                        for cp in (old.directory(work,method,g,i)/'evaluation').rglob('manifest.json'):
                            header=s.read(cp)
                            if header.get('schema')=='case2_cycle_boundary_checkpoint_v2':
                                canonical,_,_=old.physical.engine.HandoffHomePolicy().compile(record['encoding']['candidate'])
                                old.pilot.store.read(cp,header['payload']['identity'],canonical['schedule']['actions'])
                        replay[method].append(row)
                if full_source:
                    with post.readonly():post.verify(snap['source'])
                    source_unchanged(snap)
                # Reconcile ONLY publication bookkeeping for already terminal,
                # verified records. Never start or resume a physical evaluation.
                journal=post.old.Journal(root/'journal')
                events=[json.loads(line) for line in (root/'journal/progress.jsonl').read_bytes().splitlines()] if (root/'journal/progress.jsonl').exists() else []
                sealed={e['slot_id']:e['record_sha256'] for e in events if e['kind']=='fast_slot_sealed'}
                for path,record in records:
                    key=record['row']['slot_id'];digest=s.sha(path)
                    if key in sealed and sealed[key]!=digest:raise ValueError('fast_journal_binding')
                    if key not in sealed:journal.write('fast_slot_sealed',slot_id=key,record_sha256=digest,recovered_bookkeeping_only=True)
                atomic(root/'checkpoint.json',dict(counts={k:len(v) for k,v in h.items()},verified_records=len(records)))
                if st['halt'] and not any(r['row']['category']=='infrastructure_error' for _,r in records):
                    publish(root/'reviewed_bookkeeping_halts'/(str(time.time_ns())+'.json'),st['halt']);(root/'halt.json').unlink()
                result=dict(version=VERSION,status='PASS',scope_complete=st['scope_complete'],campaign_complete=st['campaign_complete'],records=len(records),source_reverified=full_source,
                    snapshot_sha256=m['snapshot_sha256'],new_records_sha256={str(p.relative_to(root)):s.sha(p) for p,_ in records})
                atomic(root/'final_verification.json',result)
            finally:publish(folder/'finish.json',dict(wall_s=time.perf_counter()-tick,scope='Entire final audit; no physical/API evaluations'))
    return result


def _export(root,output):
    import export_wf20_sealed_scientific_v1 as out
    root=Path(root).resolve();output=Path(output).resolve();m,snap,h,records=open_root(root)
    state=status(root)
    if state['halt'] or state['unknown_runs'] or state['pending'] or state['maintenance_pending'] or state['bookkeeping_pending']:raise ValueError('unconsolidated_fast_source')
    verification=load(root/'final_verification.json')
    if verification['status']!='PASS' or not verification['source_reverified'] or verification['snapshot_sha256']!=m['snapshot_sha256'] or verification['new_records_sha256']!={str(p.relative_to(root)):s.sha(p) for p,_ in records}:raise ValueError('final_verification_required')
    if output.exists() or root in output.parents or output in root.parents:raise ValueError('fresh_separate_output_required')
    output.mkdir(parents=True);rows=[];curves=[];new={r['row']['slot_id']:r for _,r in records}
    for method in ALL:
        complete=unknown=0;best=None
        for n,row in enumerate(h[method],1):
            origin='original_WF20' if n<=len(snap['rows'][method]) else VERSION
            rows.append(dict(row,source_kind=origin,source_snapshot_sha256=m['snapshot_sha256'],planning_seed=snap['manifest']['planning_seed'],generation_seed=snap['manifest']['generation_seeds'][row['generation']],proposal_seed=new.get(row['slot_id'],{}).get('raw',{}).get('seed')))
            unknown+=int(row.get('censored_infrastructure') or row['category']=='infrastructure_error');complete+=int(row['complete'])
            if row['complete'] and (best is None or row['J']<best['J']):best=row
            curves.append(dict(method=method,proposal=n,generation=row['generation'],best_J=best['J'] if best else None,best_M=best['M'] if best else None,best_A=best['A'] if best else None,
                feasible_fraction_known=complete/(n-unknown) if n>unknown else None,feasible_fraction_lower=complete/n,feasible_fraction_upper=(complete+unknown)/n))
    keys=('slot_id','method','generation','index','planning_seed','generation_seed','proposal_seed','category','complete','J','M','A','genotype','selector','candidate_sha256','reason','native_wall_s','controller_wall_s','execution_revision','collision_check_revision','source_kind','source_snapshot_sha256')
    out.csvwrite(output/'slots.csv',[{k:(None if k=='native_wall_s' and row.get('native_wall_s_unavailable') else row.get(k)) for k in keys} for row in rows]);out.csvwrite(output/'convergence.csv',curves)
    costs=[dict(slot_id=r['row']['slot_id'],**load(root/r['work']/'timing.json')) for _,r in records]
    if costs:
        costs=[dict(slot_id=c['slot_id'],slot_total_s=c['slot_total_s'],**{k:v for k,v in c.items() if k not in ('slot_id','slot_total_s')}) for c in costs]
        out.csvwrite(output/'fast_costs.csv',costs)
    (output/'convergence_J.svg').write_text(out.svg(curves,'best_J','WF20 + FAST: best feasible J'),encoding='utf-8')
    (output/'combined_rows.json').write_text(json.dumps(rows,allow_nan=False),encoding='utf-8');atomic(output/'provenance.json',dict(verification=verification,source_snapshot=snap['source'],methodology=m['methodology'],accounting=status(root)))
    return dict(output=str(output),rows=len(rows))


def export(root,output):
    root=Path(root).resolve()
    with post.lock(root/'fast.lock'):
        _,snap,_,_=open_root(root,check_source=False)
        with post.lock(family(snap['source'])):return _export(root,output)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','run','status','finalize','export','_worker'))
    p.add_argument('--root',type=Path,required=True);p.add_argument('--source',type=Path);p.add_argument('--output',type=Path)
    p.add_argument('--method',choices=METHODS);p.add_argument('--through',type=int,default=19);p.add_argument('--max-hours',type=float,default=10)
    p.add_argument('--execute',action='store_true');p.add_argument('--acknowledge-source-stopped',action='store_true')
    args=p.parse_args()
    if args.mode=='_worker':
        if not args.execute:p.error('internal worker requires parent authorization')
        open_root(args.root);physical_worker(args.root);return
    if args.mode=='prepare':
        if args.source is None:p.error('--source required')
        value=prepare(args.source,args.root,execute=args.execute,stopped=args.acknowledge_source_stopped,started=BOOT)
    elif args.mode=='run':value=run(args.root,args.method,through=args.through,max_hours=args.max_hours,execute=args.execute,started=BOOT)
    elif args.mode=='status':value=status(args.root)
    elif args.mode=='finalize':value=finalize(args.root,execute=args.execute,started=BOOT)
    else:
        if args.output is None:p.error('--output required')
        value=export(args.root,args.output)
    print(json.dumps(value,indent=2))

if __name__=='__main__':main()


