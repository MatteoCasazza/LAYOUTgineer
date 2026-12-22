"""Durable Case2 journal; bounded Windows replace retries, never operation retries.

Versioned separately to preserve preregistered physical code and old evidence.
One serialized writer per directory. JSONL is a hash-linked sequence; pending
intent permits exactly-once journal recovery, not physical action recovery.
"""
import contextlib
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
from datetime import datetime,timezone
sys.path.insert(0,str(Path(__file__).resolve().parent/'diagnostics'))
from run_case2_nominal_cold_start import Journal as LegacyJournal

DELAYS=(.005,.01,.02,.04,.08,.1,.1,.1,.1,.1,.1,.1)
ACCESS_CONFLICTS=frozenset((5,32,33))
ZERO='0'*64
SCHEMA='case2_durable_journal_intent_v2'

def encode(value):return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode('utf-8')
def digest(value):return hashlib.sha256(encode(value)).hexdigest()

def atomic_json(path,data,*,delays=DELAYS,sleep=time.sleep,on_retry=None):
    """Serialize/fsync once; retry ONLY os.replace's Windows 5/32/33.

    ACL denial also returns 5: the fixed finite bound makes it fail visibly.
    Opening, writing, fsync, serialization and unrelated errors never retry.
    """
    path=Path(path);raw=encode(data)+b'\n';temporary=None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent,prefix=path.name+'.',suffix='.tmp',delete=False) as stream:
            temporary=Path(stream.name);stream.write(raw);stream.flush();os.fsync(stream.fileno())
        for attempt in range(len(delays)+1):
            try:os.replace(temporary,path);return
            except OSError as exc:
                if os.name!='nt' or getattr(exc,'winerror',None) not in ACCESS_CONFLICTS or attempt==len(delays):raise
                if on_retry:on_retry(attempt+1,exc)
                sleep(delays[attempt])
    finally:
        if temporary is not None and temporary.exists():temporary.unlink()

def read_status(path,*,delays=DELAYS,sleep=time.sleep):
    """Optional monitor reader: bounded sharing-conflict retries, strict JSON."""
    for attempt in range(len(delays)+1):
        try:raw=Path(path).read_bytes()
        except OSError as exc:
            if os.name!='nt' or getattr(exc,'winerror',None) not in ACCESS_CONFLICTS or attempt==len(delays):raise
            sleep(delays[attempt]);continue
        return json.loads(raw)

class Journal(LegacyJournal):
    def __init__(self,directory,*,fault=None,delays=DELAYS,sleep=time.sleep,on_retry=None):
        super().__init__(directory)
        self.fault=fault;self.delays=delays;self.sleep=sleep;self.on_retry=on_retry
        self.io_stats={'replace_retries':0,'scheduled_wait_s':0.0}
        self._mutex=threading.RLock();self.sequence=0;self.previous=ZERO;self._known_size=0
        self.pending=self.directory/'journal_pending.json'
        if self.pending.exists() or (self.directory/'progress.jsonl').exists():self.recover()

    @contextlib.contextmanager
    def _writer(self):
        # OS lock is released even if the process is terminated; the lock file
        # itself is retained. A second writer fails, it is never mistaken for
        # a reader/replace conflict.
        with self._mutex:
            if os.name!='nt':raise RuntimeError('journal_windows_v2_requires_Windows')
            import msvcrt
            with (self.directory/'journal_writer.lock').open('a+b') as stream:
                if stream.seek(0,2)==0:stream.write(b'0');stream.flush()
                stream.seek(0);msvcrt.locking(stream.fileno(),msvcrt.LK_NBLCK,1)
                try:yield
                finally:stream.seek(0);msvcrt.locking(stream.fileno(),msvcrt.LK_UNLCK,1)

    def _retry(self,attempt,exc):
        self.io_stats['replace_retries']+=1;self.io_stats['scheduled_wait_s']+=self.delays[attempt-1]
        if self.on_retry:self.on_retry(attempt,exc)

    def _atomic(self,path,value):
        atomic_json(path,value,delays=self.delays,sleep=self.sleep,on_retry=self._retry)
    def _fault(self,point):
        if self.fault:self.fault(point)

    def _prefix(self,raw):
        previous=ZERO;sequence=0;last=None
        if raw and not raw.endswith(b'\n'):raise ValueError('journal_truncated_without_intent')
        for line in raw.splitlines():
            row=json.loads(line);claimed=row.get('journal_sha256')
            unsigned={k:v for k,v in row.items() if k!='journal_sha256'}
            if row.get('journal_sequence')!=sequence+1 or row.get('journal_previous_sha256')!=previous or digest(unsigned)!=claimed:
                raise ValueError('journal_chain_integrity_mismatch')
            sequence+=1;previous=claimed;last=row
        return sequence,previous,last

    def _recover_locked(self):
        log=self.directory/'progress.jsonl'
        if self.pending.exists():
            env=json.loads(self.pending.read_bytes());p=env['payload']
            if env.get('schema')!=SCHEMA or digest(p)!=env.get('sha256'):raise ValueError('journal_intent_integrity_mismatch')
            offset=p['offset'];raw=log.read_bytes() if log.exists() else b''
            if type(offset) is not int or not 0<=offset<=len(raw):raise ValueError('journal_intent_offset')
            sequence,previous,_=self._prefix(raw[:offset]);row=p['row']
            encoded=encode(row)+b'\n'
            self._prefix(raw[:offset]+encoded)
            if row['journal_sequence']!=sequence+1 or row['journal_previous_sha256']!=previous or p['status']['last_progress']!=row:
                raise ValueError('journal_intent_sequence')
            suffix=raw[offset:]
            if suffix!=encoded:
                if not encoded.startswith(suffix):raise ValueError('journal_intent_log_conflict')
                with log.open('r+b' if log.exists() else 'w+b') as stream:
                    stream.truncate(offset);stream.seek(offset);stream.write(encoded);stream.flush();os.fsync(stream.fileno())
            self._atomic(self.directory/'status.json',p['status'])
            self.pending.unlink()
        raw=log.read_bytes() if log.exists() else b''
        self.sequence,self.previous,last=self._prefix(raw);self._known_size=len(raw)
        if last is not None:
            status=json.loads((self.directory/'status.json').read_bytes())
            if status['last_progress']!=last:raise ValueError('journal_status_log_mismatch')
            self.last_progress=last;self.last_state=status['last_verified_state'];self.counts=status['counts']

    def recover(self):
        """Publish pending event/status only. Does not call an evaluator/action."""
        with self._writer():self._recover_locked()

    def write(self,event,/,**details):
        if {'journal_sequence','journal_previous_sha256','journal_sha256'} & details.keys():raise ValueError('reserved_journal_metadata')
        if 'kind' in details:
            kind=details.pop('kind')
            if 'operation_kind' in details and details['operation_kind']!=kind:raise ValueError('conflicting_operation_kind')
            details['operation_kind']=kind
        row={'utc':datetime.now(timezone.utc).isoformat(),**details,'kind':event}
        if self.ledger is not None:
            edge=getattr(self.ledger,'current_edge',None);edge_cost=getattr(self.ledger,'edge_cost',None)
            row.update(cost=self.ledger.report(),scope=getattr(self.ledger,'name',None),
                edge=edge['name'] if edge is not None else None,edge_cost=edge_cost() if callable(edge_cost) else None)
        encode(row);encode({'state':self.last_state,'counts':self.counts}) # fail before any IO
        with self._writer():
            log=self.directory/'progress.jsonl'
            if self.pending.exists() or (log.stat().st_size if log.exists() else 0)!=self._known_size:
                # Drain prior IO without replacing the caller's newer verified
                # state/counts for this genuinely new event.
                requested_state,requested_counts=self.last_state,self.counts
                self._recover_locked()
                self.last_state,self.counts=requested_state,requested_counts
            offset=log.stat().st_size if log.exists() else 0
            row.update(journal_sequence=self.sequence+1,journal_previous_sha256=self.previous)
            row['journal_sha256']=digest(row)
            status={'last_progress':row,'counts':self.counts,'cancel_file':str(self.cancel_path),
                'last_verified_state':self.last_state,'state_semantics':'engine executed state, never an IK/search probe'}
            p={'offset':offset,'row':row,'status':status}
            self._atomic(self.pending,{'schema':SCHEMA,'payload':p,'sha256':digest(p)})
            self._fault('after_prepare')
            with log.open('ab') as stream:
                stream.write(encode(row)+b'\n');stream.flush();os.fsync(stream.fileno())
            self._fault('after_append')
            self._atomic(self.directory/'status.json',status)
            self._fault('after_status')
            self.pending.unlink()
            self._fault('after_cleanup')
            self._known_size=offset+len(encode(row))+1
            self.sequence=row['journal_sequence'];self.previous=row['journal_sha256'];self.last_progress=row
