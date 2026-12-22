"""Local, deliberately non-lossless WF20 evidence contract. No simulator imports."""
import dataclasses,hashlib,json,os,shutil,tempfile
from pathlib import Path
VERSION='wf20_compact_storage_v1'
RUN_VERSION='case2_WF20_compact_storage_v1'
GIB=1024**3
M0=88.982300522;A0=1.286034758
KEEP_FIELDS=('actions','events','inventory_transitions','terminal_PLACE_witnesses','release_contact_audits','joint_target_generation','PLACE_refinements','branch_portfolios')
LOSS='Full query arrays, sampled trajectories and physical checkpoint resume are unavailable after enumerated object pruning. Preserved proofs attest a historical replay, not a new physical verification.'
def encode(v):return json.dumps(v,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
def digest(v):return hashlib.sha256(encode(v)).hexdigest()
def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for b in iter(lambda:f.read(1048576),b''):h.update(b)
 return h.hexdigest()
def read(p):return json.loads(Path(p).read_bytes())
def sealed(p):
 v=read(p)
 if not isinstance(v,dict) or not {'payload','sha256'}<=v.keys() or digest(v['payload'])!=v['sha256']:raise ValueError('invalid_seal:'+str(p))
 return v['payload']
def inside(root,rel):
 p=root/rel
 if Path(rel).is_absolute() or '..' in Path(rel).parts:raise ValueError('path_escape')
 for q in (p,*p.parents):
  if q.is_symlink() or (q.exists() and getattr(q.lstat(),'st_file_attributes',0)&0x400):raise ValueError('reparse_point')
  if q==root:break
 if not p.resolve().is_relative_to(root.resolve()):raise ValueError('path_escape')
 return p

def publish(p,v):
 """Immutable fsynced intent/record; source evidence is never overwritten."""
 p=Path(p);raw=encode(dict(payload=v,sha256=digest(v)))+b'\n';p.parent.mkdir(parents=True,exist_ok=True)
 if p.exists():
  if p.read_bytes()!=raw:raise ValueError('immutable_record_changed:'+str(p))
  return
 tmp=None
 try:
  with tempfile.NamedTemporaryFile(dir=p.parent,prefix=p.name+'.',suffix='.tmp',delete=False) as f:tmp=Path(f.name);f.write(raw);f.flush();os.fsync(f.fileno())
  try:os.link(tmp,p)
  except FileExistsError:
   if p.read_bytes()!=raw:raise ValueError('immutable_record_race')
 finally:
  if tmp is not None and tmp.exists():tmp.unlink() # owned temporary only

@dataclasses.dataclass(frozen=True)
class Policy:
 reserve_bytes:int=8*GIB
 evaluation_bytes:int=4*GIB
 batch_bytes:int=24*GIB
 max_compact_bytes:int=32*1024**2
 def __post_init__(self):
  if any(type(v) is not int or v<0 for v in dataclasses.asdict(self).values()) or self.max_compact_bytes==0:raise ValueError('storage_policy_bounds')
  if self.batch_bytes<self.reserve_bytes+4*self.evaluation_bytes:raise ValueError('batch_requires_reserve_plus_four_evaluations')
 def descriptor(self):return dict(version=VERSION,**dataclasses.asdict(self),lossless=False,external_archive=False,mid_evaluation_resume=False)

class StoragePause(BaseException):
 def __init__(self,receipt):self.receipt=receipt;super().__init__('paused_storage:'+receipt['operation'])

class Guard:
 def __init__(self,root,policy,free=None):self.root=Path(root);self.policy=policy;self.free=free or (lambda p:shutil.disk_usage(p).free);self.phase='idle';self.checks=[]
 def check(self,operation,additional=0):
  if type(additional) is not int or additional<0:raise ValueError('write_size')
  required=self.policy.batch_bytes if operation in ('batch','API') else self.policy.reserve_bytes+self.policy.evaluation_bytes if operation=='evaluation' else self.policy.reserve_bytes+additional
  available=self.free(self.root);r=dict(operation=operation,phase=self.phase,available_bytes=available,required_bytes=required,additional_bytes=additional,pass_check=available>=required,hard_reservation=False)
  self.checks.append(r)
  if not r['pass_check']:raise StoragePause(r)
  return r
