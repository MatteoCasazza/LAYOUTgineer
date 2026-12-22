"""Versioned opt-in lossless runner export, including native lazy resumes. No evaluator/planner/physical-policy changes.

Completed history is referenced from an embedded checkpoint-v2 boundary. Only
unarchived tails are serialized. compact.json is published atomically LAST.
The full decoded JSON report is reconstructible, including failed-action tails.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import sys
import time
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src'))
from thesis.benchmarks import case2_cycle_checkpoint_v2 as store
from thesis.benchmarks.case2_cycle_candidate import fingerprint
SCHEMA='case2_lossless_compact_report_v2'
HISTORY={'actions':'actions','operations':'operations','connections':'connections','events':'events',
         'inventory_transitions':'inventory_transitions','branch_portfolios':'portfolios','timeline':'timeline'}
RUNTIME=set(store.RUNTIME_FIELDS)

class CheckpointObserver:
    """Telemetry around the existing writer, never modifying its payload/policy."""
    def __init__(self,write):
        self.write=write;self.runtime_counts=dict.fromkeys(RUNTIME,0);self.wall_s=0.;self.calls=0
    def __call__(self,path,payload,**kwargs):
        pending=list(payload.get('_pending',[]));started=time.perf_counter()
        try:value=self.write(path,payload,**kwargs)
        finally:self.wall_s+=time.perf_counter()-started
        for op in pending:
            for key in RUNTIME:self.runtime_counts[key]+=len(op.get('runtime_evidence',{}).get(key,[]))
        self.calls+=1
        return value

def boundary(path,result):
    if path is None or not Path(path).exists():return None
    env=json.loads(Path(path).read_bytes())
    store.read(path,env['payload']['identity'],result['candidate']['schedule']['actions'])
    return env

def archived_runtime_counts(path):
    """Offline import only; new runs use CheckpointObserver without decoding blobs."""
    counts=dict.fromkeys(RUNTIME,0)
    p=json.loads(Path(path).read_bytes())['payload']
    for ref in p['evidence']:
        op=json.loads(store._verify(path,ref).read_bytes())
        for k in counts:counts[k]+=len(op.get('runtime_evidence',{}).get(k,[]))
    return counts

def save_compact(result,checkpoint,output,*,runtime_counts=None,fault=None):
    output=Path(output).resolve();output.parent.mkdir(parents=True,exist_ok=True)
    if output.exists():raise ValueError('compact_export_exists')
    origin=result.get('archived_evidence') or {}
    old=origin.get('history_counts',{})
    old_refs=origin.get('operations',[])
    if origin and (origin.get('schema')!=store.SCHEMA or origin.get('history_materialized') is not False):
        raise ValueError('lazy_origin_invalid')
    env=boundary(checkpoint,result)
    if env is not None:
        root=(Path(checkpoint).resolve().parent/'objects')
        if not root.is_relative_to(output.parent):raise ValueError('checkpoint_objects_outside_bundle')
        if runtime_counts is None:raise ValueError('runtime_prefix_counts_required')
        prefix=env['payload']['history_counts']
        if env['payload']['evidence'][:len(old_refs)]!=old_refs:raise ValueError('lazy_origin_not_checkpoint_prefix')
        for k in store.FIELDS:
            if old.get(k,0)!=sum(ref['counts'].get(k,0) for ref in old_refs):raise ValueError('lazy_origin_count_mismatch')
    else:
        if origin:raise ValueError('lazy_origin_without_checkpoint')
        prefix={};runtime_counts=dict.fromkeys(RUNTIME,0)
    fields={};metadata={}
    for key,value in result.items():
        if key in HISTORY or key in RUNTIME:
            if not isinstance(value,list):raise ValueError('report_list_expected:'+key)
            # Actions and commit summaries are retained by native lazy restore.
            # Other history arrays contain only this session's suffix.
            shift=old.get(HISTORY.get(key),0) if key in HISTORY and key not in ('actions','inventory_transitions') else 0
            n=prefix.get(HISTORY.get(key),0)-shift if key in HISTORY else runtime_counts.get(key,0)
            if type(n) is not int or not 0<=n<=len(value):raise ValueError('report_prefix_count:'+key)
            refs=[]
            for offset in range(n,len(value),128):
                refs.append(store._put(output,{'schema':'case2_report_tail_v1','field':key,
                    'offset':offset+shift,'rows':value[offset:offset+128]}))
                if fault:fault('after_tail')
            fields[key]={'prefix_count':n+shift,'total_count':len(value)+shift,'tail':refs}
        else:metadata[key]=value
    if origin:
        # Optional backend arrays may be absent when a resumed session has no
        # new refinement/IK (e.g. resume after final parking). Their historical
        # evidence must still appear in the complete reconstructed report.
        for key in RUNTIME:
            if key not in fields:
                fields[key]={'prefix_count':0,'total_count':0,'tail':[],
                             'optional_archive_only':True}
    payload={'schema':SCHEMA,'metadata':metadata,'fields':fields,
        'checkpoint':{'envelope':env,'objects':str(root.relative_to(output.parent)).replace('\\','/')} if env else None,
        'lazy_origin_operations':len(old_refs),
        'reconstruction':'Cold reports: exact decoded JSON. Lazy resume: complete archived history plus session tails; archived_evidence.history_materialized=True. Runtime counts/offsets are session-relative until reconstruction. No physics.',
        'compact_outcome':{k:result.get(k) for k in ('evaluation_status','failure_reasons','error','completion',
            'makespan_s','simulation_complete','validation_complete','computation','checkpoint')}}
    envelope={'schema':SCHEMA,'payload':payload,'sha256':fingerprint(payload)}
    store._atomic(output,store._encode(envelope),lambda:fault('before_manifest') if fault else None)
    return {'manifest_bytes':output.stat().st_size,'tail_objects':sum(len(v['tail']) for v in fields.values()),
        'archived_prefix_rows':sum(v['prefix_count'] for v in fields.values()),'sha256':store.file_sha(output)}

def reconstruct(path):
    path=Path(path).resolve();env=json.loads(path.read_bytes());p=env['payload']
    if env.get('schema')=='case2_lossless_compact_report_v1':
        from compact_export_v1 import reconstruct as legacy_reconstruct
        return legacy_reconstruct(path)
    if env.get('schema')!=SCHEMA or p.get('schema')!=SCHEMA or fingerprint(p)!=env.get('sha256'):
        raise ValueError('compact_integrity_mismatch')
    result=dict(p['metadata']);rows={k:[] for k in p['fields']};cp=p['checkpoint']
    old_runtime=dict.fromkeys(RUNTIME,0)
    if cp:
        ce=cp['envelope'];boundary=ce['payload'];object_root=(path.parent/cp['objects']).resolve()
        if not object_root.is_relative_to(path.parent) or object_root.name!='objects':raise ValueError('checkpoint_objects_outside_bundle')
        if ce.get('schema')!=store.SCHEMA or fingerprint(boundary)!=ce.get('sha256'):raise ValueError('checkpoint_integrity_mismatch')
        store._validate(boundary,boundary['identity'],result['candidate']['schedule']['actions'])
        logical=object_root.parent/'manifest.json'
        indexed={k:[] for k in HISTORY.values()}
        origin=result.get('archived_evidence') or {}
        old_refs=origin.get('operations',[])
        if len(old_refs)!=p['lazy_origin_operations'] or boundary['evidence'][:len(old_refs)]!=old_refs:
            raise ValueError('lazy_origin_not_checkpoint_prefix')
        for op_index,ref in enumerate(boundary['evidence']):
            op=json.loads(store._verify(logical,ref).read_bytes())
            if op['schema']!=store.EVIDENCE or op['action_id']!=ref['action_id']:raise ValueError('evidence_operation_mismatch')
            for k,v in op['history'].items():indexed[k].extend(v)
            for key in RUNTIME:
                if key in rows:
                    values=op.get('runtime_evidence',{}).get(key,[])
                    rows[key].extend(values)
                    if op_index<len(old_refs):old_runtime[key]+=len(values)
        if boundary.get('metadata'):store._verify(logical,boundary['metadata'])
        for key,source in HISTORY.items():
            if key not in rows:continue
            values=sorted(indexed[source],key=lambda x:x['index'])
            if [x['index'] for x in values]!=list(range(boundary['history_counts'][source])):raise ValueError('evidence_record_index_mismatch')
            rows[key]=[x['value'] for x in values]
    for key,stored_desc in p['fields'].items():
        desc=dict(stored_desc);runtime_shift=old_runtime.get(key,0)
        desc['prefix_count']+=runtime_shift;desc['total_count']+=runtime_shift
        if len(rows[key])!=desc['prefix_count']:raise ValueError('report_prefix_count:'+key)
        for ref in desc['tail']:
            chunk=json.loads(store._verify(path,ref).read_bytes())
            if chunk['schema']!='case2_report_tail_v1' or chunk['field']!=key or chunk['offset']+runtime_shift!=len(rows[key]):raise ValueError('report_tail_discontinuity')
            rows[key].extend(chunk['rows'])
        if len(rows[key])!=desc['total_count']:raise ValueError('report_row_count:'+key)
        if not desc.get('optional_archive_only') or rows[key]:result[key]=rows[key]
    if result.get('archived_evidence'):
        result['archived_evidence']=copy.deepcopy(result['archived_evidence'])
        result['archived_evidence']['history_materialized']=True
    return result

def export_result(result,checkpoint,directory,*,mode='extended',runtime_counts=None):
    """Default unchanged; compact requires an explicit opt-in."""
    directory=Path(directory);started=time.perf_counter()
    if mode=='compact':
        info=save_compact(result,checkpoint,directory/'compact.json',runtime_counts=runtime_counts)
    elif mode=='extended':
        from run_case2_nominal_cold_start import atomic_json
        if (directory/'result.json').exists():raise ValueError('extended_report_exists')
        atomic_json(directory/'result.json',result);info={'path':str(directory/'result.json')}
    else:raise ValueError('unknown_report_mode')
    return {'report_mode':mode,'export_wall_s':time.perf_counter()-started,**info}

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('compact',type=Path);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists():raise ValueError('reconstruction_destination_exists')
    result=reconstruct(args.compact)
    # Explicit, deferred full report publication; never touches the compact bundle.
    store._atomic(args.output,store._encode(result))
    print(json.dumps({'reconstructed':str(args.output),'bytes':args.output.stat().st_size,'sha256':store.file_sha(args.output)}))
if __name__=='__main__':main()
