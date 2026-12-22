"""Versioned maintenance optimization; frozen WF20 files stay unchanged.

No namespace/stat cache. Every eligibility check rescans the directory tree and
rereads every journal. Only the pure journal-chain result for EXACT bytes is
memoized, bounded to one maintenance call. Original pack verification is used.
"""
import contextlib, contextvars, copy, os
from collections import OrderedDict
from pathlib import Path
from thesis.experiments.wf20_compact_schema_v2 import *
from thesis.experiments import wf20_compact_retention_v2 as original
from thesis.experiments.wf20_compact_verify_v2 import verify_pack

VERSION_OPT='WF20_maintenance_optimized_v1'
_MEMO=contextvars.ContextVar('wf20_journal_exact_bytes',default=None)


class JournalMemo:
 def __init__(self,limit=16*1024**2):
  self.limit=limit;self.used=0;self.values=OrderedDict();self.hits=0;self.misses=0
 def prefix(self,raw):
  from journal_windows_v2 import Journal
  if raw in self.values:
   self.hits+=1;self.values.move_to_end(raw);return copy.deepcopy(self.values[raw])
  self.misses+=1;value=Journal._prefix(None,raw)
  if len(raw)<=self.limit:
   while self.values and self.used+len(raw)>self.limit:
    previous,_=self.values.popitem(last=False);self.used-=len(previous)
   self.values[raw]=copy.deepcopy(value);self.used+=len(raw)
  return value


@contextlib.contextmanager
def journal_cache(limit=16*1024**2):
 memo=JournalMemo(limit);token=_MEMO.set(memo)
 try:yield memo
 finally:_MEMO.reset(token)


def journal_prefix(raw):
 from journal_windows_v2 import Journal
 memo=_MEMO.get()
 return memo.prefix(raw) if memo is not None else Journal._prefix(None,raw)


def journal_paths(root):
 """One fresh scandir traversal instead of two recursive wildcard traversals.

Reparse directories are rejected conservatively. There is no cached directory
list: a new pending file or journal is seen before each original unlink step.
"""
 pending=[];journals=[];directories=[str(root)]
 while directories:
  directory=directories.pop()
  with os.scandir(directory) as entries:
   for entry in entries:
    if entry.name=='journal_pending.json':pending.append(Path(entry.path))
    if entry.name=='progress.jsonl':journals.append(Path(entry.path))
    if entry.is_dir(follow_symlinks=False):
     if getattr(entry.stat(follow_symlinks=False),'st_file_attributes',0)&0x400:raise ValueError('reparse_directory_requires_review')
     directories.append(entry.path)
 return pending,journals


def eligible(root,slot):
 root=Path(root).resolve();slot=Path(slot).resolve();inside(root,slot.relative_to(root))
 m=sealed(root/'manifest.json')
 if m['version']!=RUN_VERSION:raise ValueError('historical_root_forbidden')
 row=sealed(slot/'summary.json')
 if slot!=root/row['method']/f"generation_{row['generation']:03d}"/f"slot_{row['index']:03d}":raise ValueError('slot_path')
 if not 0<=row['generation']<20 or not 0<=row['index']<4:raise ValueError('slot_index')
 pending,journals=journal_paths(root)
 if pending:raise ValueError('pending_journal')
 from journal_windows_v2 import Journal
 for journal in journals:
  # API-session progress has its own receipt verifier in the runner.
  if 'api_sessions' in journal.parts:continue
  _,_,last=journal_prefix(journal.read_bytes())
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


def build(*args,**kwargs):
 # A new or interrupted materialization is handled by the untouched writer.
 return original.build(*args,**kwargs)


def maintain(root,*,fault=None,guard=None):
 import world_campaign_20x4_compact_storage_v2 as campaign
 root=Path(root).resolve()
 # Caller holds the original campaign writer lock, as with campaign.maintain.
 with journal_cache():
  manifest=campaign.verify(root);done=[];guard=guard or Guard(root,campaign.policy(root))
  with campaign.identity(),campaign.compact_access(root):
   for method in campaign.old.METHODS:
    for row in campaign.old.rows(root,method):
     slot=campaign.old.directory(root,method,row['generation'],row['index'])
     if row['category']=='infrastructure_error' or row.get('record_kind')=='administrative_closure':continue
     proof=campaign.old.proof(root,row) if row['complete'] else None
     pack=root/'compact_storage'/slot.relative_to(root)
     closed=(pack/'commit.json').exists() and (pack/'pruned.json').exists()
     # This existence check selects a path; it never accepts a receipt alone.
     # prune below still runs eligibility plus the ORIGINAL full verify_pack,
     # including source hashes, numerical proofs, all intent/done bindings,
     # absence of removed objects and correctness of the pruned receipt.
     if not (closed and manifest['storage']['pruning_enabled']):
      original.build(root,slot,proof=proof,policy=campaign.policy(root),guard=guard,fault=fault)
     if manifest['storage']['pruning_enabled']:
      prune(root,slot,enabled=True,fault=fault)
     done.append(row['slot_id'])
  return done
