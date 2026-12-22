"""Compact atomic boundaries and content-addressed immutable operation evidence.

Resume verifies every referenced byte, but never decodes historical trajectories.
Only explicit expand() builds the extended legacy-shaped history.
"""
import copy
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile

from thesis.benchmarks import case2_cycle_checkpoint as legacy
from thesis.benchmarks.case2_cycle_candidate import fingerprint

SCHEMA='case2_cycle_boundary_checkpoint_v2'
EVIDENCE='case2_operation_evidence_v2'
FIELDS=('actions','operations','connections','events','inventory_transitions','timeline','portfolios')
RUNTIME_FIELDS=('queries','terminal_PLACE_witnesses','release_contact_audits',
                'joint_target_generation','PLACE_refinements')
identity=legacy.identity

def _encode(value):
    return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode('utf-8')

def file_sha(path):
    digest=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda:stream.read(1048576),b''):digest.update(block)
    return digest.hexdigest()

def _atomic(path,data,before_replace=None):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True);temporary=None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent,prefix=path.name+'.',suffix='.tmp',delete=False) as stream:
            temporary=Path(stream.name);stream.write(data);stream.flush();os.fsync(stream.fileno())
        if before_replace:before_replace()
        os.replace(temporary,path)
    finally:
        if temporary is not None and temporary.exists():temporary.unlink()

def _object_path(path,ref):
    digest=ref.get('sha256','')
    if not re.fullmatch('[0-9a-f]{64}',digest):raise ValueError('evidence_digest_invalid')
    root=Path(path).parent/'objects';target=root/(digest+'.json')
    if root.is_symlink() or target.is_symlink():raise ValueError('evidence_symlink_forbidden')
    return target

def _verify(path,ref):
    target=_object_path(path,ref)
    if not target.is_file():raise ValueError('evidence_missing:'+ref['sha256'])
    if target.stat().st_size!=ref['bytes'] or file_sha(target)!=ref['sha256']:
        raise ValueError('evidence_integrity_mismatch:'+ref['sha256'])
    return target

def _put(path,value):
    data=_encode(value);digest=hashlib.sha256(data).hexdigest()
    ref={'sha256':digest,'bytes':len(data)};target=_object_path(path,ref)
    target.parent.mkdir(parents=True,exist_ok=True)
    if target.exists():_verify(path,ref);return ref
    temporary=None
    try:
        with tempfile.NamedTemporaryFile(dir=target.parent,suffix='.tmp',delete=False) as stream:
            temporary=Path(stream.name);stream.write(data);stream.flush();os.fsync(stream.fileno())
        # Atomic create-if-absent: never replace a published immutable object.
        try:os.link(temporary,target)
        except FileExistsError:_verify(path,ref)
    finally:
        if temporary is not None and temporary.exists():temporary.unlink()
    return ref

def _summary_commits(rows):
    return [{k:copy.deepcopy(v) for k,v in row.items() if k!='state'} for row in rows]

def _validate(p,expected,actions):
    if fingerprint(p['identity'])!=fingerprint(expected):raise ValueError('checkpoint_identity_mismatch')
    n=p['next_action_index']
    if type(n) is not int or not 0<=n<=len(actions):raise ValueError('checkpoint_action_cursor')
    ids=[a['id'] for a in actions[:n]]
    if p['completed_action_ids']!=ids:raise ValueError('checkpoint_action_prefix')
    summaries=p['history_summary'];rows=summaries['actions']
    if [a['id'] for a in rows]!=ids or any(a['status']!='pass' for a in rows):
        raise ValueError('checkpoint_incomplete_action')
    tasks=[a['task'] for a in actions[:n] if a['kind']=='task'];state=p['state']
    if state['inventory']!={f'P{i}':'installed_goal' if i==0 or f'P{i}' in tasks else 'source' for i in range(8)}:
        raise ValueError('checkpoint_inventory_or_commit_prefix')
    if [c['task'] for c in summaries['inventory_transitions']]!=tasks:
        raise ValueError('checkpoint_inventory_or_commit_prefix')
    if any(a['holding'] is not None or a['tool_closed'] for a in state['robots'].values()):
        raise ValueError('checkpoint_requires_completed_release_retreat')
    if any(x['phase']=='carried' or x['holder'] is not None or x['attachment'] is not None for x in state['parts'].values()):
        raise ValueError('checkpoint_carried_piece_at_boundary')
    if state['time_s']<0 or (rows and state['time_s']!=rows[-1]['end_time_s']):raise ValueError('checkpoint_clock')
    cost=p['consumed']
    if any(type(cost[k]) is not int or cost[k]<0 for k in ('samples','segments','ik_trials','cad_verifications')) or not cost['wall_time_s']>=0:
        raise ValueError('checkpoint_consumed_budget')
    refs=p['evidence']
    if [x['action_id'] for x in refs]!=ids:raise ValueError('checkpoint_evidence_prefix')
    for field in FIELDS:
        if sum(x['counts'].get(field,0) for x in refs)!=p['history_counts'][field]:
            raise ValueError('checkpoint_evidence_count_mismatch')

def read(path,expected,actions):
    envelope=json.loads(Path(path).read_bytes())
    if envelope.get('schema')!=SCHEMA or fingerprint(envelope['payload'])!=envelope.get('sha256'):
        raise ValueError('checkpoint_integrity_mismatch')
    p=envelope['payload'];_validate(p,expected,actions)
    for ref in p['evidence']:_verify(path,ref)
    if p.get('metadata'):_verify(path,p['metadata'])
    return p

def write(path,payload,*,fault=None):
    """Publish blobs first and atomically replace the small manifest LAST."""
    p={k:v for k,v in payload.items() if not k.startswith('_')}
    refs=list(p.get('evidence',[]))
    pending=payload.get('_pending',[])
    for operation in pending:
        ref=_put(path,operation)
        refs.append({**ref,'action_id':operation['action_id'],
                     'counts':{k:len(v) for k,v in operation['history'].items()}})
        if fault:fault('after_evidence')
    p['evidence']=refs
    if '_metadata' in payload:p['metadata']=_put(path,payload['_metadata'])
    for ref in refs:_verify(path,ref)
    if p.get('metadata'):_verify(path,p['metadata'])
    envelope={'schema':SCHEMA,'payload':p,'sha256':fingerprint(p)}
    _atomic(path,_encode(envelope),lambda:fault('before_manifest_replace') if fault else None)
    payload.update(evidence=refs)
    if 'metadata' in p:payload['metadata']=p['metadata']
    payload.pop('_pending',None);payload.pop('_metadata',None)
    if '_context' in payload:payload['_context']['evidence']=refs

def restore(payload,engine,result):
    # legacy.restore validates installed goals and applies only the persistent state.
    thin={'state':payload['state'],'history':{k:[] for k in FIELDS}}
    thin['history']['actions']=payload['history_summary']['actions']
    thin['history']['inventory_transitions']=payload['history_summary']['inventory_transitions']
    legacy.restore(thin,engine,result)
    engine._checkpoint_v2={'evidence':list(payload['evidence']),
        'metadata':payload.get('metadata'),'history_counts':dict(payload['history_counts']),
        'offsets':{k:len(thin['history'][k]) for k in FIELDS},
        'bases':{k:0 if k in ('actions','inventory_transitions') else payload['history_counts'][k] for k in FIELDS},
        'runtime_offsets':dict.fromkeys(RUNTIME_FIELDS,0)}
    result['archived_evidence']={'schema':SCHEMA,'operations':list(payload['evidence']),
        'history_counts':dict(payload['history_counts']),'history_materialized':False}

def capture(engine,result,identity_value,next_index,actions):
    ctx=getattr(engine,'_checkpoint_v2',None)
    if ctx is None:
        ctx={'evidence':[],'history_counts':dict.fromkeys(FIELDS,0),
             'offsets':dict.fromkeys(FIELDS,0),'bases':dict.fromkeys(FIELDS,0),
             'runtime_offsets':dict.fromkeys(RUNTIME_FIELDS,0),'metadata':None}
        engine._checkpoint_v2=ctx
    history={'actions':result['actions'],'operations':result['operations'],
        'connections':engine.connections,'events':engine.events,'inventory_transitions':engine.commits,
        'timeline':engine.timeline,'portfolios':getattr(engine,'portfolios',[])}
    p={'identity':copy.deepcopy(identity_value),'next_action_index':next_index,
        'completed_action_ids':[a['id'] for a in actions[:next_index]],'state':copy.deepcopy(engine.state),
        'consumed':engine.ledger.report(),'history_summary':{
            'actions':copy.deepcopy(result['actions']),
            'inventory_transitions':_summary_commits(engine.commits)},
        'history_counts':dict(ctx['history_counts']),'evidence':list(ctx['evidence']),
        'metadata':ctx['metadata'],'resume_semantics':'completed actions skipped; incomplete action restarts; evidence loaded only on request',
        '_context':ctx}
    if next_index>len(ctx['evidence']):
        if next_index!=len(ctx['evidence'])+1:raise ValueError('checkpoint_nonsequential_capture')
        operation={'schema':EVIDENCE,'action_id':actions[next_index-1]['id'],'history':{},'runtime_evidence':{}}
        for k,rows in history.items():
            start=ctx['offsets'][k]
            operation['history'][k]=[{'index':ctx['bases'][k]+i,'value':v} for i,v in enumerate(rows[start:],start)]
            p['history_counts'][k]=ctx['bases'][k]+len(rows)
            ctx['offsets'][k]=len(rows)
        for k in RUNTIME_FIELDS:
            rows=result.get(k,[]);start=ctx['runtime_offsets'][k]
            operation['runtime_evidence'][k]=rows[start:];ctx['runtime_offsets'][k]=len(rows)
        p['_pending']=[operation];ctx['history_counts']=dict(p['history_counts'])
    return p

def migrate(source,destination,actions,*,identity_value=None,source_provenance=None):
    """One explicit, lossless migration. Never writes to the v1 source."""
    destination=Path(destination)
    if destination.exists() or (destination.parent/'objects').exists():raise ValueError('migration_destination_exists')
    source=Path(source);source_hash=file_sha(source)
    envelope=json.loads(source.read_bytes());old=envelope['payload']
    if envelope.get('schema')!=legacy.SCHEMA or envelope.get('sha256')!=fingerprint(old):
        raise ValueError('checkpoint_integrity_mismatch')
    if identity_value is not None:
        normalized=copy.deepcopy(identity_value)
        normalized['runtime_sha256']=old['identity']['runtime_sha256']
        if fingerprint(normalized)!=fingerprint(old['identity']):raise ValueError('migration_identity_change_forbidden')
        allowed={str(Path(__file__).resolve()),str(Path(__file__).with_name('case2_cycle_actions.py')),
                 str(Path(__file__).with_name('case2_evaluator.py'))}
        previous=old['identity']['runtime_sha256'];current=identity_value['runtime_sha256']
        if set(current)!=set(previous)|{str(Path(__file__).resolve())}:
            raise ValueError('migration_runtime_set_mismatch')
        for name,digest in current.items():
            if name in allowed:
                if file_sha(name)!=digest:raise ValueError('migration_current_runtime_hash_mismatch')
            elif previous.get(name)!=digest:raise ValueError('migration_runtime_change_forbidden:'+name)
    history=old['history'];ids=old['completed_action_ids']
    buckets={key:{'schema':EVIDENCE,'action_id':key,'history':{k:[] for k in FIELDS},
                  'runtime_evidence':{}} for key in ids}
    extra_history={k:v for k,v in history.items() if k not in FIELDS}
    for field in FIELDS:
        for i,row in enumerate(history.get(field,[])):
            if field=='actions':key=row['id']
            elif field=='operations':key=row.get('action')
            elif field=='inventory_transitions':key=row.get('task')
            else:key=row.get('task') or row.get('to') or row.get('stage')
            if key not in buckets:raise ValueError('migration_unassigned_evidence:'+field)
            buckets[key]['history'][field].append({'index':i,'value':row})
    metadata={'schema':'case2_checkpoint_provenance_v2',
        'source_file_sha256':source_hash,'source_payload_sha256':envelope['sha256'],
        'source_path':str(source.resolve()),'original_identity':old['identity'],
        'original_extra':{k:v for k,v in old.items() if k not in
            ('identity','next_action_index','completed_action_ids','state','consumed','history')},
        'original_history_keys':list(history),'extra_history':extra_history,
        'storage_identity_change':identity_value is not None and fingerprint(identity_value)!=fingerprint(old['identity'])}
    if source_provenance is not None:metadata['copy_provenance']=copy.deepcopy(source_provenance)
    if identity_value is not None:
        metadata['runtime_changes']={k:{'before':old['identity']['runtime_sha256'].get(k),'after':v}
            for k,v in identity_value['runtime_sha256'].items() if old['identity']['runtime_sha256'].get(k)!=v}
    p={'identity':copy.deepcopy(identity_value or old['identity']),
        'next_action_index':old['next_action_index'],'completed_action_ids':list(ids),
        'state':copy.deepcopy(old['state']),'consumed':copy.deepcopy(old['consumed']),
        'history_summary':{'actions':copy.deepcopy(history['actions']),
            'inventory_transitions':_summary_commits(history['inventory_transitions'])},
        'history_counts':{k:len(history.get(k,[])) for k in FIELDS},'evidence':[],
        '_pending':list(buckets.values()),'_metadata':metadata,
        'resume_semantics':old.get('resume_semantics')}
    probe=dict(p);probe['evidence']=[{'action_id':key,'counts':{
        k:len(v) for k,v in buckets[key]['history'].items()}} for key in ids]
    _validate(probe,p['identity'],actions)
    write(destination,p)
    if file_sha(source)!=source_hash:raise ValueError('migration_source_changed')
    return {k:v for k,v in p.items() if not k.startswith('_')}

def expand(path,expected,actions,*,original_identity=False):
    p=read(path,expected,actions);history={k:[] for k in FIELDS};runtime={}
    for ref in p['evidence']:
        operation=json.loads(_verify(path,ref).read_bytes())
        if operation['schema']!=EVIDENCE or operation['action_id']!=ref['action_id']:
            raise ValueError('evidence_operation_mismatch')
        for k,rows in operation['history'].items():history[k].extend(rows)
        for k,rows in operation.get('runtime_evidence',{}).items():runtime.setdefault(k,[]).extend(rows)
    for k,rows in history.items():
        rows.sort(key=lambda x:x['index'])
        if [x['index'] for x in rows]!=list(range(p['history_counts'][k])):
            raise ValueError('evidence_record_index_mismatch')
        history[k]=[x['value'] for x in rows]
    metadata=json.loads(_verify(path,p['metadata']).read_bytes()) if p.get('metadata') else {}
    extras=metadata.get('original_extra',{})
    result={**extras,'identity':metadata['original_identity'] if original_identity else p['identity'],
        'next_action_index':p['next_action_index'],'completed_action_ids':p['completed_action_ids'],
        'state':p['state'],'consumed':p['consumed'],
        'history':{k:history.get(k,metadata.get('extra_history',{}).get(k)) for k in metadata.get('original_history_keys',FIELDS)}}
    if runtime:result['runtime_evidence']=runtime
    result.setdefault('resume_semantics',p.get('resume_semantics'))
    return result
