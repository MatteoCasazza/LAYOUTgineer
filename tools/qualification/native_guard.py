"""Child-only native qualification guard, also loaded in CAD workers.

Python auditing is not an OS filesystem sandbox for native extension internals.
Validated native filenames and post-run input hashes supplement this boundary.
"""
import atexit
import json
import os
from pathlib import Path
import sys
import platform
import ctypes
from ctypes import wintypes
# Actual host facts supplied by the parent; avoids Windows metadata subprocesses.
if os.environ.get("LAYOUTGINEER_PLATFORM_FACTS"):
 facts=json.loads(os.environ["LAYOUTGINEER_PLATFORM_FACTS"])
 platform._uname_cache=platform.uname_result(*facts[:5])
 platform._Processor.get=staticmethod(lambda:facts[5])

ROOT=Path(os.environ['LAYOUTGINEER_NATIVE_ROOT']).resolve()
OUT=Path(os.environ['LAYOUTGINEER_NATIVE_OUTPUT']).resolve()
FORBIDDEN=[Path(p).resolve() for p in json.loads(os.environ['LAYOUTGINEER_NATIVE_FORBIDDEN'])]
CAD=Path(os.environ['LAYOUTGINEER_CAD_PYTHON']).resolve()
EVENTS=[]
PROTECTED=[ROOT/p for p in ('src','scripts','tests','assets','results','config')]
ALLOWED_SCRIPTS={str((ROOT/p).resolve()).casefold() for p in (
 'src/thesis/simulation/case2/cad_worker.py',
 'scripts/case2/diagnostics/case2_p1_p0_cad_fallback.py',
 'scripts/case2/diagnostics/case2_p3_p0_cad_fallback.py')}

def canonical(value):
 if not isinstance(value,(str,bytes,os.PathLike)):return None
 try:return Path(os.fsdecode(value)).resolve()
 except (ValueError,OSError):return None

def within(p,root):
 return p==root or p.is_relative_to(root)

removed=[p for p in sys.path if p and any(within(Path(p).resolve(),r) for r in FORBIDDEN)]
sys.path[:]=[p for p in sys.path if p not in removed]

def flush():
 data={'pid':os.getpid(),'events':EVENTS,'removed_forbidden_import_paths':len(removed),
       'python':sys.version.split()[0],'interpreter':str(Path(sys.executable).resolve())}
 with (OUT/('guard_'+str(os.getpid())+'.json')).open('w',encoding='utf8') as stream:json.dump(data,stream,indent=2)

def deny(kind,event,details=None):
 item={'kind':kind,'event':event}
 if details:item.update(details)
 EVENTS.append(item);flush()
 raise PermissionError('Native qualification forbids '+kind+': '+event)

def audit(event,args):
 if event in ('open','os.listdir','os.scandir'):
  candidate=canonical(args[0])
  if candidate and any(within(candidate,r) for r in FORBIDDEN):deny('source_or_Downloads_access',event)
 if event=='open':
  candidate=canonical(args[0]);flags=args[2] or 0
  if flags & (os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND):
   if candidate and any(within(candidate,r) for r in PROTECTED):deny('immutable_input_write',event)
 elif event in ('os.remove','os.rmdir','os.mkdir','os.rename','os.chmod','os.utime','os.link','os.symlink'):
  for value in args[:2] if event in ('os.rename','os.link','os.symlink') else args[:1]:
   candidate=canonical(value)
   if candidate and any(within(candidate,r) for r in FORBIDDEN+PROTECTED):deny('immutable_input_mutation',event)
 if event.startswith('socket.') and event in ('socket.connect','socket.connect_ex','socket.getaddrinfo','socket.bind'):
  frame=sys._getframe();stack=[]
  for i in range(8):
   if frame is None:break
   stack.append({'module':frame.f_globals.get('__name__'),'function':frame.f_code.co_name});frame=frame.f_back
  deny('network',event,{'call_stack':stack})
 if event=='subprocess.Popen':
  executable,argv=args[:2]
  if isinstance(argv,str):
   count=ctypes.c_int()
   parse=ctypes.WinDLL('shell32',use_last_error=True).CommandLineToArgvW
   parse.argtypes=[wintypes.LPCWSTR,ctypes.POINTER(ctypes.c_int)]
   parse.restype=ctypes.POINTER(wintypes.LPWSTR)
   pointer=parse(argv,ctypes.byref(count))
   if not pointer:deny('unapproved_subprocess',event)
   try:argv=[pointer[i] for i in range(count.value)]
   finally:
    free=ctypes.WinDLL('kernel32').LocalFree
    free.argtypes=[ctypes.c_void_p];free.restype=ctypes.c_void_p
    free(ctypes.cast(pointer,ctypes.c_void_p))
  if not isinstance(argv,(list,tuple)):deny('unapproved_subprocess',event)
  exe=canonical(executable if executable is not None else argv[0])
  scripts=[canonical(a) for a in argv[1:] if isinstance(a,str) and a.endswith('.py')]
  flags=[a for a in argv[1:] if not (isinstance(a,str) and a.endswith('.py'))]
  if exe!=CAD or len(scripts)!=1 or str(scripts[0]).casefold() not in ALLOWED_SCRIPTS or any(a not in ('-B','-u','--worker') for a in flags):
   deny('unapproved_subprocess',event)
  EVENTS.append({'kind':'allowed_CAD_worker','event':event});flush()

sys.addaudithook(audit)
atexit.register(flush)
flush()
os.environ["LAYOUTGINEER_NATIVE_GUARD_ACTIVE"]="1"
