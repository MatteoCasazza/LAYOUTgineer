"""Technical N=2 continuation: preserve ip2, charge actual cumulative runner wall."""
import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import shutil
import sys
import time
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import iteration_cost_pilot_v1 as old
read,sha,sealed,unsealed=old.read,old.sha,old.sealed,old.unsealed
VERSION='case2_technical_continuation_wall_v1'


def inventory(root):
    return {p.relative_to(root).as_posix():sha(p) for p in sorted(Path(root).rglob('*')) if p.is_file()}


def control(root):return Path(root)/'continuation'


def source_evidence(source):
    old.verify(source)
    if any(source.rglob('journal_pending.json')):raise ValueError('source_has_unresolved_journal')
    for path in source.rglob('progress.jsonl'):
        _,_,last=old.engine.Journal._prefix(None,path.read_bytes())
        if last!=read(path.parent/'status.json')['last_progress']:raise ValueError('source_journal_status')
    rr={m:old.rows(source,m) for m in old.METHODS}
    pending=[]
    for method,g,i in old.initial_slots():
        d=old.slot_dir(source,method,g,i)
        if not (d/'proposal.json').exists():raise ValueError('initial_proposals_not_all_bound')
        if not (d/'summary.json').exists():pending.append([method,g,i])
    if any((source/m/'generation_001').exists() for m in ('ga','base','rcp')):raise ValueError('source_already_refined')
    api={m:old.engine.api_accounting(source/m) for m in old.METHODS}
    wall=sum(unsealed(p)['wall_s'] for p in (source/'invocations').glob('*.json'))
    physics=sum(r.get('evaluation_wall_s',0) or 0 for rows in rr.values() for r in rows)
    apitime=sum(x['generation_wall_s'] for x in api.values())
    return {'files':inventory(source),'manifest_sha256':sha(source/'manifest.json'),'pending':pending,
        'sealed_slots':{r['pilot_slot']:sha(old.slot_dir(source,m,r.get('iteration_index',0),int(r['pilot_slot'].split('/s')[1]))/'summary.json') for m,rows in rr.items() for r in rows},
        'arm_manifest_sha256':{m:sha(source/m/'manifest.json') for m in old.METHODS},
        'API_receipt_sha256':{p.relative_to(source).as_posix():sha(p) for p in source.glob('*/generation_*/api.json')},
        'API_response_sha256':{p.relative_to(source).as_posix():sha(p) for p in source.glob('*/generation_*/attempt_*_response.json')},
        'physical_entries':sum(bool(r.get('physics_executed')) for rows in rr.values() for r in rows),'API':api,
        'past_wall_s':wall,'past_API_wall_s':apitime,'past_physics_wall_s':physics,'past_overhead_wall_s':wall-apitime-physics}


def prepare(source,root,*,wall_limit_s=7200,technical=False):
    source,root=Path(source).resolve(),Path(root).resolve()
    old.common.base.check_branch()
    if root.exists() or root==source or source in root.parents:raise ValueError('fresh_separate_root_required')
    if not 0<wall_limit_s<=7200:raise ValueError('wall_limit')
    evidence=source_evidence(source)
    if read(source/'manifest.json')['technical_fake_only']!=technical:raise ValueError('fake_real_mixing')
    shutil.copytree(source,root)
    if inventory(root)!=evidence['files'] or inventory(source)!=evidence['files']:raise ValueError('copy_integrity')
    c=control(root);c.mkdir();(c/'journal').mkdir()
    sealed(c/'provenance.json',{'source_root':str(source),**evidence})
    m={'schema':VERSION,'N':2,'source_root':str(source),'provenance_sha256':sha(c/'provenance.json'),
        'code_sha256':sha(Path(__file__)),'technical_fake_only':technical,'wall_limit_s':wall_limit_s,
        'wall_semantics':'cooperative cumulative measured runner wall: past + new invocations; excludes idle between commands; check before a new API batch or physical evaluation; an already started operation may overrun; not a hard two-hour deadline',
        'candidate_budget_s':[120,600,1800],'pending_order':sorted(evidence['pending'],key=lambda s:(s[2],old.METHODS.index(s[0]))),
        'refinement_order':['ga','base','rcp'],'initial_proposals_imported':24,'initial_physical_entries_imported':evidence['physical_entries'],
        'no_initial_regeneration':True,'no_cache':True,'feedback_version':old.feedback.VERSION,
        'stop':'cooperative wall limit, infrastructure/integrity error, initial review FAIL, or N=2; pending stay pending',
        'crash':'sealed child/response reused; uncertain API is never resent; unclosed controller invocation halts with unknown wall and requires explicit offline adjudication, never silently resets budget'}
    sealed(c/'manifest.json',m)
    (c/'manifest.sha256').write_text(sha(c/'manifest.json')+'\n',encoding='ascii')
    verify(root);return publish(root)


def verify(root):
    root=Path(root).resolve();c=control(root);m=unsealed(c/'manifest.json')
    if sha(c/'manifest.json')!=(c/'manifest.sha256').read_text().strip() or m['schema']!=VERSION:raise ValueError('continuation_manifest_integrity')
    if m['code_sha256']!=sha(Path(__file__)) or sha(c/'provenance.json')!=m['provenance_sha256']:raise ValueError('continuation_code_provenance_integrity')
    p=unsealed(c/'provenance.json');source=Path(p['source_root'])
    if inventory(source)!=p['files']:raise ValueError('historical_source_changed')
    for rel,digest in p['files'].items():
        if sha(root/rel)!=digest:raise ValueError('imported_file_changed:'+rel)
    old.verify(root)
    # New event artifacts are bound independently from the imported immutable journal.
    log=c/'journal/progress.jsonl'
    if log.exists() and not (log.parent/'journal_pending.json').exists():
        _,_,last=old.engine.Journal._prefix(None,log.read_bytes())
        if last!=read(log.parent/'status.json')['last_progress']:raise ValueError('continuation_journal_status')
        for line in log.read_bytes().splitlines():
            e=json.loads(line)
            if e['kind'] in ('proposal_bound','evaluation_sealed'):
                method,g,i=e['slot'].split('/');d=old.slot_dir(root,method,int(g[1:]),int(i[1:]))
                name,key=('proposal.json','proposal_sha256') if e['kind']=='proposal_bound' else ('summary.json','summary_sha256')
                if sha(d/name)!=e[key]:raise ValueError('continuation_event_artifact_integrity')
            if e['kind']=='batch_received':
                d=root/e['method']/f"generation_{e['iteration']:03d}"
                if sha(d/'api.json')!=e['receipt_sha256'] or sha(d/'batch_accounting_v3.json')!=e['ledger_sha256']:raise ValueError('continuation_batch_integrity')
    for pth in (c/'invocations').glob('*/finish.json'):unsealed(pth)
    return m


_original_emit=old.emit
@contextmanager
def scoped(root):
    # Leave imported journal/progress/allocations intact; reused evaluator and decoder unchanged.
    def emit(_root,key,kind,**data):return _original_emit(control(root),key,kind,**data)
    with patch.object(old,'emit',emit),patch.object(old,'publish',lambda _:None):yield


def publish(root):
    root=Path(root);c=control(root);m=unsealed(c/'manifest.json');p=unsealed(c/'provenance.json')
    methods={};apiwall=physics=0
    for method in old.METHODS:
        rr=old.rows(root,method);api=old.engine.api_accounting(root/method)
        pp=list((root/method).glob('*/proposal_*/proposal.json'))
        physical=sum(bool(r.get('physics_executed')) for r in rr)
        methods[method]={'consumed':len(pp),'sealed':len(rr),'pending':[str(x.parent.relative_to(root)) for x in pp if not x.with_name('summary.json').exists()],
            'physical_entries':physical,'API':api,'complete':sum(bool(x.get('complete')) for x in rr),
            'best':min((x for x in rr if x.get('complete') and x.get('J') is not None),key=lambda x:x['J'],default=None)}
        apiwall+=api['generation_wall_s'];physics+=sum(r.get('evaluation_wall_s',0) or 0 for r in rr)
    runs=list((c/'invocations').glob('*/start.json'));unfinished=[str(x.parent.relative_to(c)) for x in runs if not x.with_name('finish.json').exists()]
    newwall=sum(unsealed(x.with_name('finish.json'))['wall_s'] for x in runs if x.with_name('finish.json').exists())
    result={'schema':VERSION,'methods':methods,'historical_wall_s':p['past_wall_s'],'new_wall_s':newwall,'total_measured_wall_s':p['past_wall_s']+newwall,
        'historical_API_wall_s':p['past_API_wall_s'],'new_API_wall_s':apiwall-p['past_API_wall_s'],
        'historical_physics_wall_s':p['past_physics_wall_s'],'new_physics_wall_s':physics-p['past_physics_wall_s'],
        'historical_overhead_wall_s':p['past_overhead_wall_s'],'new_overhead_wall_s':newwall-(apiwall-p['past_API_wall_s'])-(physics-p['past_physics_wall_s']),
        'overhead_scope':'residual runner wall, including gates, verification, export; unfinished operation timing is unknown, not zero',
        'wall_limit_s':m['wall_limit_s'],'cooperative':True,'wall_unknown_invocations':unfinished,
        'physical_entries_imported':p['physical_entries'],'physical_entries_new':sum(v['physical_entries'] for v in methods.values())-p['physical_entries'],
        'review_status':unsealed(root/'review.json')['status'] if (root/'review.json').exists() else 'NOT_RUN',
        'halt':unsealed(c/'halt.json') if (c/'halt.json').exists() else None}
    old.atomic_json(c/'progress.json',{'payload':result,'sha256':old.fingerprint(result)})
    return result


def resume(root,phase,*,execute=False,clients=None,evaluate=None,sleep_fn=time.sleep,fault=None,clock=time.perf_counter):
    began=clock();root=Path(root).resolve();m=verify(root);c=control(root)
    if not execute:raise ValueError('explicit_execute_required')
    if m['technical_fake_only']!=(clients is not None or evaluate is not None):raise ValueError('fake_real_mixing')
    if m['technical_fake_only'] and evaluate is None:raise ValueError('fake_backend_required')
    if phase not in ('pending','refinement'):raise ValueError('phase')
    manager=c/'manager';manager.mkdir(exist_ok=True)
    with old.engine.Journal(manager)._writer(),scoped(root):
        old.engine.Journal(c/'journal').recover()
        progress=publish(root)
        if progress['halt']:return progress
        if progress['wall_unknown_invocations']:
            sealed(c/'halt.json',{'reason':'unclosed_invocation_unknown_wall','invocations':progress['wall_unknown_invocations']})
            return publish(root)
        if phase=='refinement' and not old.review_ready(root):return progress
        spent=progress['total_measured_wall_s']
        if spent+clock()-began>=m['wall_limit_s']:return progress
        d=c/'invocations'/str(time.time_ns());d.mkdir(parents=True)
        sealed(d/'start.json',{'phase':phase,'started_unix_s':time.time(),'prior_wall_s':spent})
        def available():return spent+clock()-began<m['wall_limit_s']
        try:
            if phase=='refinement':
                # Same GA operators, own feedback for each VLM; check wall before each batch.
                for method in ('ga','base','rcp'):
                    if not available():return None
                    work=[s for s in old.phase_slots('refinement') if s[0]==method]
                    with patch.object(old,'phase_slots',lambda _phase,w=work:w):
                        if not old.bind_phase(root,'refinement',clients or {},sleep_fn,fault):
                            sealed(c/'halt.json',{'reason':'API_infrastructure_error','method':method});return None
            work=[tuple(s) for s in m['pending_order']] if phase=='pending' else old.phase_slots('refinement')
            work.sort(key=lambda s:(s[2],old.METHODS.index(s[0])))
            for method,g,i in work:
                output=old.slot_dir(root,method,g,i)
                if (output/'summary.json').exists():
                    old.emit(root,'seal:'+old.slot_key(method,g,i),'evaluation_sealed',slot=old.slot_key(method,g,i),summary_sha256=sha(output/'summary.json'))
                    continue
                if not available():return None
                record=read(output/'proposal.json')
                old.emit(root,'entry:'+old.slot_key(method,g,i),'physical_entry_authorized',slot=old.slot_key(method,g,i),candidate_sha256=record['candidate_sha256'])
                row=old.seal_result(root,method,g,i,record,evaluate,None,fault)
                if row is None:return None
                if row['category']=='infrastructure_error':
                    sealed(c/'halt.json',{'reason':'physical_infrastructure_error','slot':old.slot_key(method,g,i)});return None
            if phase=='pending':old.emit(root,'pending_completed','pending_completed',review_required=True)
        finally:
            sealed(d/'finish.json',{'phase':phase,'wall_s':clock()-began,'finished_unix_s':time.time()})
            publish(root)
    return unsealed(c/'progress.json')


def review(root):
    root=Path(root).resolve();verify(root);c=control(root)
    manager=c/'manager';manager.mkdir(exist_ok=True)
    with old.engine.Journal(manager)._writer(),scoped(root):
        old.engine.Journal(c/'journal').recover()
        p=publish(root)
        if p['halt'] or p['wall_unknown_invocations']:raise ValueError('unresolved_continuation')
        began=time.perf_counter();d=c/'invocations'/str(time.time_ns());d.mkdir(parents=True)
        sealed(d/'start.json',{'phase':'review','started_unix_s':time.time()})
        try:return old._review(root)
        finally:
            sealed(d/'finish.json',{'phase':'review','wall_s':time.perf_counter()-began,'finished_unix_s':time.time()});publish(root)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('prepare','verify','status','resume','review-first-iteration'))
    parser.add_argument('--root',type=Path,required=True);parser.add_argument('--source',type=Path)
    parser.add_argument('--phase',choices=('pending','refinement'));parser.add_argument('--execute-continuation',action='store_true')
    a=parser.parse_args()
    if a.mode=='prepare':result=prepare(a.source,a.root)
    elif a.mode=='verify':result={'integrity':'PASS','N':verify(a.root)['N']}
    elif a.mode=='status':verify(a.root);result=publish(a.root)
    elif a.mode=='review-first-iteration':result=review(a.root)
    else:
        if not a.phase:parser.error('--phase required')
        result=resume(a.root,a.phase,execute=a.execute_continuation) or unsealed(control(a.root)/'progress.json')
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
