"""Bounded Windows native qualification; jobs own kill-on-close process trees."""
import ctypes
import argparse
from ctypes import wintypes
import datetime
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tempfile
import time

ROOT=Path(__file__).resolve().parents[2]
RECEIPTS=ROOT/'outputs/phase4c1'


def digest(path):
 return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class Job:
 def __init__(self):
  class Basic(ctypes.Structure):
   _fields_=[('PerProcessUserTimeLimit',ctypes.c_longlong),('PerJobUserTimeLimit',ctypes.c_longlong),('LimitFlags',wintypes.DWORD),('MinimumWorkingSetSize',ctypes.c_size_t),('MaximumWorkingSetSize',ctypes.c_size_t),('ActiveProcessLimit',wintypes.DWORD),('Affinity',ctypes.c_size_t),('PriorityClass',wintypes.DWORD),('SchedulingClass',wintypes.DWORD)]
  class IO(ctypes.Structure):
   _fields_=[(name,ctypes.c_ulonglong) for name in ['ReadOperationCount','WriteOperationCount','OtherOperationCount','ReadTransferCount','WriteTransferCount','OtherTransferCount']]
  class Extended(ctypes.Structure):
   _fields_=[('BasicLimitInformation',Basic),('IoInfo',IO),('ProcessMemoryLimit',ctypes.c_size_t),('JobMemoryLimit',ctypes.c_size_t),('PeakProcessMemoryUsed',ctypes.c_size_t),('PeakJobMemoryUsed',ctypes.c_size_t)]
  self.kernel=ctypes.WinDLL('kernel32',use_last_error=True)
  self.kernel.CreateJobObjectW.restype=wintypes.HANDLE
  self.kernel.CreateJobObjectW.argtypes=[ctypes.c_void_p,wintypes.LPCWSTR]
  self.kernel.SetInformationJobObject.argtypes=[wintypes.HANDLE,ctypes.c_int,ctypes.c_void_p,wintypes.DWORD]
  self.kernel.AssignProcessToJobObject.argtypes=[wintypes.HANDLE,wintypes.HANDLE]
  self.kernel.TerminateJobObject.argtypes=[wintypes.HANDLE,wintypes.UINT]
  self.kernel.CloseHandle.argtypes=[wintypes.HANDLE]
  self.handle=self.kernel.CreateJobObjectW(None,None)
  if not self.handle:raise ctypes.WinError(ctypes.get_last_error())
  info=Extended();info.BasicLimitInformation.LimitFlags=0x2000
  if not self.kernel.SetInformationJobObject(self.handle,9,ctypes.byref(info),ctypes.sizeof(info)):
   self.close();raise ctypes.WinError(ctypes.get_last_error())
 def assign(self,process):
  if not self.kernel.AssignProcessToJobObject(self.handle,wintypes.HANDLE(int(process._handle))):
   process.kill();raise ctypes.WinError(ctypes.get_last_error())
 def stop(self):
  if not self.kernel.TerminateJobObject(self.handle,124):raise ctypes.WinError(ctypes.get_last_error())
 def close(self):
  if self.handle:self.kernel.CloseHandle(self.handle);self.handle=None


def main():
 global RECEIPTS
 parser=argparse.ArgumentParser(description=__doc__)
 parser.add_argument("--only",nargs="+",choices=["N01","N02","N03","N04","N05","N06","N07","N08","N09"])
 parser.add_argument("--resource-config",type=Path,default=ROOT/"config/resources.phase4b.local.json")
 options=parser.parse_args();selected=options.only
 root_receipts=RECEIPTS
 root_receipts.mkdir(parents=True,exist_ok=True)
 history=[root_receipts/"native_execution.json",*root_receipts.glob("attempt_*/native_execution.json")]
 prior=sum(json.loads(p.read_text("utf8")).get("native_total_elapsed_s",0.) for p in history if p.exists())
 RECEIPTS=root_receipts/("attempt_"+datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%S%fZ"))
 RECEIPTS.mkdir(exist_ok=False)
 sys.path.insert(0,str(ROOT/'src'))
 from thesis.resources import ResourceManager
 base=Path(tempfile.mkdtemp(prefix='layoutgineer_native_'));clone=base/'checkout';different=base/'different_cwd';different.mkdir()
 subprocess.run(['git','clone','--no-local','--no-hardlinks',str(ROOT),str(clone)],check=True,capture_output=True)
 subprocess.run(['git','-C',str(clone),'remote','remove','origin'],check=True,capture_output=True)
 overlays=['tools/qualification/native_guard.py','tools/qualification/native_pytest_guard.py','tools/qualification/native_cad_checks.py','tests/native/test_native_qualification.py']
 for rel in overlays:
  dest=clone/rel;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(ROOT/rel,dest)
 active=ResourceManager(config_file=options.resource_config.resolve(),environ={})
 isolated=ResourceManager(project_root=clone,environ={})
 manifest=json.loads((ROOT/'config/resources.manifest.json').read_text('utf8'))['resources']
 for row in manifest:
  dest=isolated.resolve(row['category'],row['relative_path'],required=False)
  if not dest.exists():
   source=active.resource(row['id']).path;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(source,dest)
  assert digest(dest)==row['sha256'],row['id']
 cad_python=active.cad_interpreter()
 cfg=clone/'config/resources.native.local.json';cfg.write_text(json.dumps({'schema':1,'cad_python':str(cad_python)}),encoding='utf8')
 bootstrap=clone/'src/sitecustomize.py'
 bootstrap.write_text(chr(10).join(["import sys,os,traceback","if os.environ.get('LAYOUTGINEER_NATIVE_ROOT'):"," try:","  sys.path.insert(0,os.path.join(os.environ['LAYOUTGINEER_NATIVE_ROOT'],'tools','qualification'))","  import native_guard"," except BaseException:","  traceback.print_exc()","  os._exit(78)",""]),encoding='utf8')
 original_paths=subprocess.check_output(['git','-C',str(clone),'ls-files','-z','--','src','scripts','tests'],text=True).split('\0')
 original_paths=[p for p in original_paths if p]
 # Include all guarded native inputs and the instrumentation overlay in post-checks.
 protected={str((clone/rel).relative_to(clone)):digest(clone/rel) for rel in original_paths}
 for row in manifest:
  path=isolated.resolve(row['category'],row['relative_path'],required=False);protected[path.relative_to(clone).as_posix()]=digest(path)
 for rel in overlays+['src/sitecustomize.py']:protected[rel]=digest(clone/rel)
 info=platform.uname();facts=[info.system,'native-isolated',info.release,info.version,info.machine,info.processor]
 common=dict(os.environ);pybase=Path(sys.executable).parent
 common['PATH']=os.pathsep.join(map(str,[pybase,pybase/'Library/bin',pybase/'Scripts']))+os.pathsep+common.get('PATH','')
 common['PYTHONPATH']=os.pathsep.join(map(str,[clone/'tools/qualification',clone/'src',clone/'tests',clone/'scripts/case2']))
 common.update(PYTHONDONTWRITEBYTECODE='1',PYTEST_DISABLE_PLUGIN_AUTOLOAD='1',LAYOUTGINEER_NATIVE_ROOT=str(clone),LAYOUTGINEER_NATIVE_FORBIDDEN=json.dumps([str(ROOT.parent/'thesis'),str(ROOT),str(Path.home()/'Downloads')]),LAYOUTGINEER_CAD_PYTHON=str(cad_python),LAYOUTGINEER_RCP_CONTRACT='fanuc_resources_v1',LAYOUTGINEER_RESOURCE_CONFIG=str(cfg),LAYOUTGINEER_PLATFORM_FACTS=json.dumps(facts))
 for key in ['GEMINI_API','GEMINI_API_KEY','GOOGLE_API_KEY','OPENAI_API_KEY']:common.pop(key,None)
 case1='tests/test_industrial_kitting_pybullet.py::TestIndustrialKittingPyBullet::'
 seq='tests/test_industrial_kitting_sequence_validator.py::TestIndustrialKittingSequenceValidator::'
 new='tests/native/test_native_qualification.py::'
 jobs=[('N01',[case1+x for x in ['test_complete_scene_loads','test_scene_contains_nine_bodies','test_station_position_matches_resolved_scene','test_robot_base_matches_candidate']]+[new+'test_case1_native_asset_readback'],clone),
       ('N02',[seq+'test_all_twenty_seven_6d_waypoints_have_analytical_ik',seq+'test_all_6d_waypoints_have_collision_free_endpoint_branch'],clone),
       ('N03',[new+'test_case2_endpoint_smoke_from_resolver'],different),
       ('N04',None,different),
       ('N05',[new+'test_CAD_worker_real_IPC_and_nominal_pair'],different),
       ('N06',[new+'test_case1_one_frozen_best_layout'],clone),
       ('N07',[new+'test_case2_persistent_initial_state_native'],different),
       ('N08',[new+'test_case1_scene_matches_authoritative_physical_objects'],clone),
       ('N09',[new+'test_case2_one_P1_operation_with_unchanged_defaults'],different)]
 receipts=[];elapsed=0.
 initial={'clone':str(clone),'baseline':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),'overlay_files':{rel:digest(clone/rel) for rel in overlays+['src/sitecustomize.py']},'protected':protected,'python':sys.version.split()[0],'cad_python':str(cad_python),'prior_native_elapsed_s':prior,'jobs':[]}
 (RECEIPTS/'native_execution.json').write_text(json.dumps(initial,indent=2),encoding='utf8')
 for identity,selectors,cwd in jobs:
  if selected and identity not in selected:continue
  remaining=1800.-prior-elapsed
  if remaining<=0:
   receipts.append({'id':identity,'status':'NOT_RUN_TOTAL_BUDGET'});continue
  out=clone/'outputs/native'/identity;out.mkdir(parents=True,exist_ok=False)
  env=dict(common);env['LAYOUTGINEER_NATIVE_OUTPUT']=str(out)
  if selectors:
   args=[sys.executable,'-B','-m','pytest','-p','no:cacheprovider','-p','native_pytest_guard','--rootdir',str(clone),'--basetemp',str(out/'pytest_tmp'),'--junitxml',str(out/'junit.xml'),'-q']
   for node in selectors:
    filename,*suffix=node.split('::');args.append('::'.join([str(clone/filename),*suffix]))
  else:
   args=[str(cad_python),'-B',str(clone/'tools/qualification/native_cad_checks.py')]
   cb=cad_python.parent;env['PATH']=os.pathsep.join(map(str,[cb,cb/'Library/bin',cb/'Scripts']))+os.pathsep+env['PATH']
  start=time.monotonic();job=Job();timed_out=False
  try:
   with (out/'console.log').open('x',encoding='utf8') as console:
    proc=subprocess.Popen(args,cwd=cwd,env=env,stdout=console,stderr=subprocess.STDOUT,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
    job.assign(proc)
    try:proc.wait(timeout=min(300.,remaining))
    except subprocess.TimeoutExpired:
     timed_out=True;job.stop();proc.wait(timeout=15.)
   code=proc.returncode
  finally:job.close()
  duration=time.monotonic()-start;elapsed+=duration
  row={'id':identity,'exit_code':code,'status':'EXTERNAL_TIMEOUT' if timed_out else 'PASS' if code==0 else 'FAIL','wall_s':duration,'output':str(out),'cwd':str(cwd),'external_limit_s':min(300.,remaining),'selectors':selectors,'process_tree_kill_on_close':True,'native_total_elapsed_s':elapsed}
  receipts.append(row);initial['jobs']=receipts
  (RECEIPTS/'native_execution.json').write_text(json.dumps(initial,indent=2),encoding='utf8')
  print(json.dumps(row),flush=True)
 drift=[rel for rel,expected in protected.items() if not (clone/rel).is_file() or digest(clone/rel)!=expected]
 initial.update(native_total_elapsed_s=elapsed,protected_input_drift=drift,protected_input_count=len(protected))
 (RECEIPTS/'native_execution.json').write_text(json.dumps(initial,indent=2),encoding='utf8')
 print(json.dumps({'native_elapsed_s':elapsed,'aggregate_native_elapsed_s':prior+elapsed,'input_drift':drift,'clone':str(clone),'receipt':str(RECEIPTS/'native_execution.json')}),flush=True)
 assert not drift


if __name__=='__main__':main()
