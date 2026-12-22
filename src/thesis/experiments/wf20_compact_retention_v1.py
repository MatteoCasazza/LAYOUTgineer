"""Transactional local evidence reduction. Only enumerated sealed-slot objects."""
import json,os,time
from pathlib import Path
from thesis.experiments.wf20_compact_schema_v1 import *
from thesis.experiments.wf20_compact_verify_v1 import verify_record,verify_pack

def eligible(root,slot):
 root=Path(root).resolve();slot=Path(slot).resolve();inside(root,slot.relative_to(root))
 m=sealed(root/'manifest.json')
 if m['version']!=RUN_VERSION:raise ValueError('historical_root_forbidden')
 row=sealed(slot/'summary.json')
 if slot!=root/row['method']/f"generation_{row['generation']:03d}"/f"slot_{row['index']:03d}":raise ValueError('slot_path')
 if not 0<=row['generation']<20 or not 0<=row['index']<4:raise ValueError('slot_index')
 if any(root.rglob('journal_pending.json')):raise ValueError('pending_journal')
 from journal_windows_v2 import Journal
 for journal in root.rglob('progress.jsonl'):
  # API-session progress has its own receipt verifier in the runner.
  if 'api_sessions' in journal.parts:continue
  _,_,last=Journal._prefix(None,journal.read_bytes())
  if last!=read(journal.with_name('status.json'))['last_progress']:raise ValueError('journal_changed')
 journal=root/'journal/progress.jsonl'
 if not journal.exists():raise ValueError('slot_journal_required')
 if not any(e.get('kind')=='slot_sealed' and e.get('method')==row['method'] and e.get('generation')==row['generation'] and e.get('index')==row['index'] and e.get('summary_sha256')==sha(slot/'summary.json') for e in map(json.loads,journal.read_text().splitlines())):raise ValueError('slot_journal_binding')
 if any(not p.with_name('finish.json').exists() for p in root.glob('invocations/*/start.json')):raise ValueError('active_or_uncertain_invocation')
 if row.get('category')=='infrastructure_error' or row.get('record_kind')=='administrative_closure' or row.get('evaluation_status') in ('execution_interrupted','interrupted_unknown'):raise ValueError('uncertain_not_eligible')
 child=slot/'evaluation'
 for p in child.glob('state.json'):
  s=read(p)
  if s.get('active') is not None or not s.get('finished'):raise ValueError('native_not_terminal')
 if any(p.name.endswith('.tmp') for p in slot.rglob('*') if p.is_file()):raise ValueError('unsealed_temporary_file')
 return row

def _iter_values(native,field):
 """Bounded by a source object, not by the entire query history."""
 p=sealed(native);count=0;checkpoint=p.get('checkpoint')
 if p.get('lazy_origin_operations',0):raise ValueError('lazy_origin_not_qualified')
 if checkpoint:
  env=checkpoint['envelope'];header=env['payload']
  if digest(header)!=env.get('sha256'):raise ValueError('embedded_checkpoint_seal')
  for ref in header['evidence']:
   obj=inside(native.parent,checkpoint['objects'])/(ref['sha256']+'.json')
   if obj.stat().st_size!=ref['bytes'] or sha(obj)!=ref['sha256']:raise ValueError('checkpoint_object_integrity')
   op=read(obj);source={'branch_portfolios':'portfolios'}.get(field,field)
   values=(x['value'] for x in op['history'][source]) if source in op.get('history',{}) else iter(op.get('runtime_evidence',{}).get(field,[]))
   for value in values:count+=1;yield value
 desc=p['fields'].get(field)
 if desc:
  if count!=desc['prefix_count']:raise ValueError('field_prefix:'+field)
  for ref in desc.get('tail',[]):
   obj=inside(native.parent,'objects')/(ref['sha256']+'.json')
   if sha(obj)!=ref['sha256'] or obj.stat().st_size!=ref['bytes']:raise ValueError('tail_integrity')
   part=read(obj)
   if part['field']!=field or part['offset']!=count:raise ValueError('tail_discontinuity')
   for value in part['rows']:count+=1;yield value
  if count!=desc['total_count']:raise ValueError('field_count')
 elif count:raise ValueError('unindexed_field')

def _values(native,field):return list(_iter_values(native,field))

def query_proof(native):
 counts={};first={}
 for q in _iter_values(native,'queries'):
  key=json.dumps([q.get('task'),q.get('phase'),q.get('robot'),q.get('status')],separators=(',',':'))
  counts[key]=counts.get(key,0)+1
  # Exact first observation for each task/phase/robot/status; never a global infeasibility claim.
  if key not in first:first[key]=q
 return dict(counts=counts,first_observations=first,scope='Measured query observations, not proof of whole-layout impossibility')

def build(root,slot,*,proof=None,policy=None,guard=None,fault=None):
 root=Path(root).resolve();slot=Path(slot).resolve();pack=root/'compact_storage'/slot.relative_to(root);policy=policy or Policy()
 if (pack/'commit.json').exists():return verify_pack(root,slot)[0]
 row=eligible(root,slot);encoding=sealed(slot/'encoding.json')
 # Verify every source byte before recording an exclusion, including hardlink aliases.
 cache={};objects=[];retained={}
 for rel,h in row['artifacts'].items():
  p=inside(slot,rel);s=p.stat();key=(s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns)
  if key not in cache:cache[key]=sha(p)
  if cache[key]!=h:raise ValueError('source_artifact_hash')
  if 'objects' in Path(rel).parts:objects.append(dict(path=rel,sha256=h,bytes=s.st_size,device=s.st_dev,inode=s.st_ino,mtime_ns=s.st_mtime_ns,links=s.st_nlink))
  else:retained[rel]=h
 actual={p.relative_to(slot).as_posix() for p in slot.rglob('*') if p.is_file() and 'objects' in p.relative_to(slot).parts}
 if actual!={e['path'] for e in objects}:raise ValueError('unsealed_object_not_eligible')
 retained['summary.json']=sha(slot/'summary.json')
 natives=list((slot/'evaluation').glob('0000_*/compact_000.json'))
 if (slot/'physical_started.json').exists() and len(natives)!=1:raise ValueError('physical_compact_required')
 native=sealed(natives[0]) if len(natives)==1 else None
 evidence={};header=None
 if native:
  queries=query_proof(natives[0])
  for field in KEEP_FIELDS:evidence[field]=_values(natives[0],field)
  evidence['connections_summary']=[{k:v for k,v in c.items() if k not in ('replay','trajectory','path','samples')} for c in _values(natives[0],'connections')]
  evidence['connections_omitted_fields']=[{k:dict(sha256=digest(v),count=len(v) if isinstance(v,(list,dict)) else None) for k,v in c.items() if k in ('replay','trajectory','path','samples')} for c in _values(natives[0],'connections')]
  if native.get('checkpoint'):header=native['checkpoint']['envelope']['payload']
  replay=natives[0].parent/'continuous_replay/compact.json'
  if row['complete']:
   marker=native['metadata']['continuous_replay']
   if sha(replay)!=marker['compact_sha256']:raise ValueError('replay_hash')
   # Replay contact/witness arrays are independently materialized and verified too.
   for f in ('terminal_PLACE_witnesses','release_contact_audits'):
    evidence['continuous_replay_'+f]=_values(replay,f)
 checkpoint_metadata=None
 if header and header.get('metadata'):
  ref=header['metadata'];obj=inside(natives[0].parent,native['checkpoint']['objects'])/(ref['sha256']+'.json')
  if sha(obj)!=ref['sha256'] or obj.stat().st_size!=ref['bytes']:raise ValueError('checkpoint_metadata_integrity')
  checkpoint_metadata=read(obj)
 record=dict(J_components=dict(M=.5*row['M']/M0,A=.5*row['A']/A0) if row['complete'] else None,query_proof=queries if native else None,checkpoint_metadata=checkpoint_metadata,schema=VERSION,loss=LOSS,row=row,source_summary=row,summary_payload_sha256=digest(row),source_summary_sha256=sha(slot/'summary.json'),encoding=encoding,native=dict(metadata=native['metadata'],fields=native['fields']) if native else None,checkpoint=header,evidence=evidence,evidence_counts={k:len(v) for k,v in evidence.items()},incumbent_proof=proof if row['complete'] else None,source_manifest_sha256=sha(root/'manifest.json'),source_code_sha256=sealed(root/'manifest.json')['code_sha256'],retained_API_scope='All generation context, prompts, feedback, raw responses, receipts and token metadata remain in their original non-object files.')
 verify_record(record)
 if len(encode(record))>policy.max_compact_bytes:raise ValueError('compact_size_cap_requires_explicit_review')
 for entry in objects:
  rel=Path(entry['path'])
  if len(rel.parts)<4 or rel.parts[0]!='evaluation' or not rel.parts[1].startswith('0000_'):raise ValueError('unrecognized_object_store')
 objects.sort(key=lambda e:e['path']);manifest=dict(schema=VERSION,slot_id=row['slot_id'],objects=objects,retained_sha256=retained,record_sha256=digest(record))
 if guard:guard.check('compact_write',len(encode(record))+len(encode(manifest)))
 publish(pack/'record.json',record);publish(pack/'manifest.json',manifest)
 if fault:fault('before_commit')
 # Independent source-binding verification before immutable commit.
 for rel,h in retained.items():
  if sha(inside(slot,rel))!=h:raise ValueError('source_changed_during_materialization')
 verify_record(sealed(pack/'record.json'))
 publish(pack/'commit.json',dict(status='PASS',manifest_sha256=sha(pack/'manifest.json'),record_sha256=sha(pack/'record.json')))
 if fault:fault('after_commit')
 return verify_pack(root,slot,check_objects=True)[0]

def prune(root,slot,*,enabled=False,fault=None):
 if not enabled:raise ValueError('explicit_pruning_enable_required')
 root=Path(root).resolve();slot=Path(slot).resolve();eligible(root,slot);record,m=verify_pack(root,slot,check_objects=True);pack=root/'compact_storage'/slot.relative_to(root)
 if (pack/'pruned.json').exists():return sealed(pack/'pruned.json')
 for i,e in enumerate(m['objects']):
  # Recheck closure before each unlink; never silently include a newly created file.
  eligible(root,slot);p=inside(slot,e['path']);intent=pack/'steps'/f'{i:06d}_intent.json';done=pack/'steps'/f'{i:06d}_done.json';v=dict(index=i,path=e['path'],entry_sha256=digest(e))
  if p.exists():
   s=p.stat()
   if (s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns)!=(e['device'],e['inode'],e['bytes'],e['mtime_ns']) or sha(p)!=e['sha256']:raise ValueError('object_changed_before_unlink')
   publish(intent,v)
   if fault:fault('before_unlink')
   p.unlink() # sole source-data deletion; exact committed objects entry only
   if fault:fault('after_unlink')
  elif not intent.exists():raise ValueError('missing_without_intent')
  publish(done,v)
 publish(pack/'pruned.json',dict(manifest_sha256=sha(pack/'manifest.json'),removed_paths=len(m['objects']),loss=LOSS))
 if fault:fault('after_pruned')
 verify_pack(root,slot);return sealed(pack/'pruned.json')

def claims(root):
 root=Path(root);missing={};proofs={}
 for commit in root.glob('compact_storage/*/generation_*/slot_*/commit.json'):
  slot=root/commit.parent.relative_to(root/'compact_storage');record,m=verify_pack(root,slot)
  if record['row']['complete']:proofs[record['row']['slot_id']]=record['incumbent_proof']
  for e in m['objects']:
   p=inside(slot,e['path'])
   if not p.exists():missing[str(p.resolve())]=e['sha256']
 return missing,proofs
