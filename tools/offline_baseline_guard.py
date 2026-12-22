"""Offline guard and per-test reporting; never changes imported research code."""
import os,pathlib,json,socket,subprocess,sys,time,platform
# Reporting metadata only: avoid platform.node() spawning cmd.exe on Windows.
platform.node=lambda: 'offline-local'
# Cache actual platform facts before the no-child-process test barrier.
platform.uname()
N=pathlib.Path(os.environ['LAYOUTGINEER_NEW_ROOT']).resolve()
O=pathlib.Path(os.environ['LAYOUTGINEER_REPORT_ROOT']).resolve()
forbidden=[pathlib.Path(p).resolve() for p in json.loads(os.environ.get('LAYOUTGINEER_FORBIDDEN_ROOTS','[]'))]
if os.environ.get('LAYOUTGINEER_SOURCE_ROOT'):forbidden.append(pathlib.Path(os.environ['LAYOUTGINEER_SOURCE_ROOT']).resolve())
IMPORTED=json.loads((N/'docs/migration/import_provenance.json').read_text('utf8'))
protected={str((N/x['path']).resolve()).casefold() for x in IMPORTED['imported']}
events=[];reports=[]

def forbidden_path(candidate):
 return candidate and any(candidate==str(root).casefold() or candidate.startswith(str(root).casefold()+os.sep) for root in forbidden)

# The installed interpreter may add an editable historical source through .pth.
# Remove forbidden import roots in this child only; never edit the environment.
removed_import_paths=[p for p in sys.path if p and forbidden_path(str(pathlib.Path(p).resolve()).casefold())]
sys.path[:]=[p for p in sys.path if p not in removed_import_paths]

def sanitize(reason):
 for root in forbidden:reason=reason.replace(str(root),'<FORBIDDEN_ROOT>')
 return reason.replace(str(N),'<REPO_ROOT>').replace(str(O),'<REPORT_ROOT>')
extra=N/'docs/migration/dependency_additions.json'
if extra.exists():protected.update(str((N/x['path']).resolve()).casefold() for x in json.loads(extra.read_text('utf8'))['added'])
def path(value):
 if not isinstance(value,(str,bytes,os.PathLike)):return None
 try:return str(pathlib.Path(os.fsdecode(value)).resolve()).casefold()
 except (ValueError,OSError):return None
def audit(event,args):
 writing=False;targets=[]
 if event in ('os.listdir','os.scandir') and forbidden_path(path(args[0])):
  events.append(dict(kind='original_fallback_guard',event=event));raise PermissionError('Listing forbidden source tree is prohibited')
 if event=='open':
  p,mode,flags=args
  candidate=path(p)
  if forbidden_path(candidate):
   events.append(dict(kind='original_fallback_guard',event=event));raise PermissionError('Reading original thesis from migrated baseline is prohibited; qualify/copy the dependency explicitly')
  writing=bool(flags & (os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND));targets=[p]
 elif event in ['os.remove','os.rmdir','os.mkdir','os.rename','os.chmod','os.utime','os.link','os.symlink']:
  writing=True;targets=list(args[:2]) if event in ['os.rename','os.link','os.symlink'] else [args[0]]
 if writing:
  for target in targets:
   p=path(target)
   if p and (forbidden_path(p) or p in protected):
    events.append(dict(kind='write_guard',event=event));raise PermissionError('Original/imported immutable input write prohibited by baseline guard')
 if event in ['socket.connect','socket.getaddrinfo','subprocess.Popen']:
  events.append(dict(kind='external_guard',event=event));raise RuntimeError('Network and subprocess execution prohibited by offline baseline')
sys.addaudithook(audit)
def forbid(label):
 def no(*a,**kw):events.append(dict(kind='native_or_provider_guard',event=label));raise RuntimeError('Offline baseline prohibited '+label)
 return no
# Import dependencies, then prevent every actual native/provider entry used by these paths.
import pybullet
for name in ['connect','loadURDF','calculateInverseKinematics','stepSimulation']:
 if hasattr(pybullet,name):setattr(pybullet,name,forbid('pybullet.'+name))
from google import genai
genai.Client=forbid('google.genai.Client')
SKIP={'tests/test_case2_candidate_domain.py::test_public_api_valid_and_invalid_do_not_even_import_pybullet':'Requires isolated Python subprocess; global offline execution disallows child processes in this baseline.','tests/test_case2_part_pair_cad.py::test_P2_direct_provenance_and_actual_STEP_exports':'Requires additional historical P2 checkpoint fixture closure not included in initial allowlist; primitive fake CAD decisions are tested separately.'}
def pytest_collection_modifyitems(config,items):
 import pytest
 for item in items:
  if item.nodeid.split('[',1)[0] in SKIP:item.add_marker(pytest.mark.skip(reason=SKIP[item.nodeid.split('[',1)[0]]))
def pytest_runtest_logreport(report):
 if report.when=='call' or report.when in ('setup','teardown') and report.outcome!='passed':
  reason=None
  if report.outcome=='skipped':reason=str(report.longrepr[-1]) if isinstance(report.longrepr,tuple) else str(report.longrepr)
  elif report.outcome=='failed':reason=str(report.longrepr)
  if reason:reason=sanitize(reason)
  reports.append(dict(nodeid=report.nodeid,phase=report.when,outcome=report.outcome,duration_s=report.duration,reason=reason))
def pytest_sessionfinish(session,exitstatus):
 out=O/'offline_baseline_results.json'
 with out.open('x',encoding='utf8') as f:json.dump(dict(exit_status=exitstatus,tests=reports,guard_events=events,network_allowed=False,physics_allowed=False,subprocess_allowed=False,code_modified_for_pass=False,removed_forbidden_import_paths=len(removed_import_paths)),f,indent=2)

def pytest_collectreport(report):
 if report.failed:
  reason=sanitize(str(report.longrepr))
  reports.append(dict(nodeid=report.nodeid,phase='collection',outcome='failed',duration_s=0.0,reason=reason))
