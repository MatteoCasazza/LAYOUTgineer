"""Bounded installed-wheel native qualification with no source-library fallback."""
import argparse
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
from run_native import Job

ROOT=Path(__file__).resolve().parents[2]


def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):return json.loads(path.read_text('utf-8'))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--wheel',type=Path,required=True);parser.add_argument('--asset-root',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();output=args.output.resolve();asset=args.asset_root.resolve();wheel=args.wheel.resolve()
    if not output.is_relative_to(ROOT/'outputs/phase4e'):parser.error('Use a NEW Phase4E output')
    output.mkdir(parents=True,exist_ok=False)
    base=Path(tempfile.mkdtemp(prefix='layoutgineer_wheel_qualified_'));venv=base/'venv';guard=base/'guard';guard.mkdir()
    env=dict(os.environ);env['PYTHONDONTWRITEBYTECODE']='1'
    for key in ['PYTHONPATH','LAYOUTGINEER_ROOT','LAYOUTGINEER_RESOURCE_CONFIG','GEMINI_API','GEMINI_API_KEY','GOOGLE_API_KEY','OPENAI_API_KEY']:env.pop(key,None)
    subprocess.run([sys.executable,'-B','-m','venv','--without-pip','--system-site-packages',str(venv)],check=True,env=env)
    python=venv/'Scripts/python.exe'
    subprocess.run([sys.executable,'-B','-m','pip','--disable-pip-version-check','--python',str(python),'install','--no-index','--no-deps','--no-cache-dir',str(wheel)],check=True,env=env)
    pybase=Path(sys.executable).parent;env['PATH']=os.pathsep.join(map(str,[pybase,pybase/'Library/bin',pybase/'Scripts']))+os.pathsep+env.get('PATH','')
    resource_config=asset/'config/resources.native.local.json'
    staged=subprocess.run([str(python),'-I','-B','-m','layoutgineer','resources','prepare-runtime','--source-root',str(asset),'--config',str(resource_config)],cwd=base,env=env,capture_output=True,text=True,timeout=120)
    (output/'stage.log').write_text(staged.stdout+'\n'+staged.stderr,encoding='utf-8')
    if staged.returncode:raise RuntimeError('Installed runtime staging failed; see stage.log')
    runtime=Path(json.loads(staged.stdout)['runtime_root']);cfg=runtime/'config/resources.installed.local.json';cad=Path(read(cfg)['cad_python'])
    code=(ROOT/'tools/qualification/native_guard.py').read_text('utf-8-sig')
    needle='EVENTS=[]'
    addition="""INSTALLED=Path(os.environ['LAYOUTGINEER_INSTALLED_ROOT']).resolve()
ALLOWED_SCRIPTS.update(str((INSTALLED/p).resolve()).casefold() for p in (
 'src/thesis/simulation/case2/cad_worker.py',
 'scripts/case2/diagnostics/case2_p1_p0_cad_fallback.py',
 'scripts/case2/diagnostics/case2_p3_p0_cad_fallback.py'))
PROTECTED.append(INSTALLED)
"""
    # Insert AFTER the original allowlist/protected initialization.
    marker='\n\ndef canonical(value):'
    assert marker in code;code=code.replace(marker,'\n'+addition+marker,1)
    (guard/'native_guard.py').write_text(code,encoding='utf-8')
    shutil.copyfile(ROOT/'tools/qualification/native_pytest_guard.py',guard/'native_pytest_guard.py')
    (guard/'sitecustomize.py').write_text("import native_guard\n",encoding='utf-8')
    plugin="""import json,sys
from pathlib import Path
import layoutgineer,thesis
import native_guard
assert Path(layoutgineer.__file__).resolve().is_relative_to(Path(sys.prefix).resolve())
assert Path(thesis.__file__).resolve().is_relative_to(Path(sys.prefix).resolve())
with (native_guard.OUT/'installed_imports.json').open('x',encoding='utf-8') as stream:
 json.dump(dict(prefix=sys.prefix,current=layoutgineer.__file__,legacy=thesis.__file__),stream,indent=2)
"""
    (guard/'installed_assertions.py').write_text(plugin,encoding='utf-8')
    info=platform.uname();facts=[info.system,'installed-wheel-isolated',info.release,info.version,info.machine,info.processor]
    env.update(PYTEST_DISABLE_PLUGIN_AUTOLOAD='1',PYTHONPATH=os.pathsep.join(map(str,[guard,asset/'tests',runtime/'scripts/case2'])),
        LAYOUTGINEER_NATIVE_ROOT=str(asset),LAYOUTGINEER_NATIVE_FORBIDDEN=json.dumps([str(ROOT),str(ROOT.parent/'thesis'),str(Path.home()/'Downloads'),str(asset/'src'),str(asset/'scripts')]),
        LAYOUTGINEER_INSTALLED_ROOT=str(runtime),LAYOUTGINEER_CAD_PYTHON=str(cad),LAYOUTGINEER_RCP_CONTRACT='fanuc_resources_v1',LAYOUTGINEER_RESOURCE_CONFIG=str(cfg),LAYOUTGINEER_PLATFORM_FACTS=json.dumps(facts))
    protected={}
    for directory in [runtime/'site-packages/layoutgineer',runtime/'site-packages/thesis',runtime/'assets',runtime/'results',runtime/'config',runtime/'scripts',runtime/'tests']:
        if directory.is_dir():
            for path in directory.rglob('*'):
                if path.is_file() and '__pycache__' not in path.parts:protected[str(path.relative_to(runtime))]=digest(path)
    reports=[ROOT/'outputs/phase4c1/native_execution.json',*(ROOT/'outputs/phase4c1').glob('attempt_*/native_execution.json')]
    prior=sum(read(p).get('native_total_elapsed_s',0.) for p in reports if p.is_file())
    prior+=sum(read(p).get('native_total_elapsed_s',0.) for p in (ROOT/'outputs/phase4e').rglob('installed_execution.json'))
    receipt=dict(wheel_sha256=digest(wheel),wheel=wheel.name,asset_workspace=str(asset),environment=str(venv),runtime_root=str(runtime),
        system_site_packages=True,scientific_packages_reused_read_only=True,original_environment_changed=False,
        prior_native_wall_s=prior,jobs=[],protected_count=len(protected),guard_sha256=digest(guard/'native_guard.py'))
    elapsed=0.;different=base/'different_cwd';different.mkdir()
    selectors={'W03':'test_case2_endpoint_smoke_from_resolver','W05':'test_CAD_worker_real_IPC_and_nominal_pair','W06':'test_case1_one_frozen_best_layout'}
    for identity,name in selectors.items():
        remaining=1800.-prior-elapsed
        if remaining<=0:raise RuntimeError('Authorized aggregate native budget exhausted')
        out=base/identity;out.mkdir();env['LAYOUTGINEER_NATIVE_OUTPUT']=str(out)
        command=[str(python),'-B','-m','pytest','-p','no:cacheprovider','-p','native_pytest_guard','-p','installed_assertions',
                 '--rootdir',str(asset),'--basetemp',str(out/'pytest_tmp'),'--junitxml',str(out/'junit.xml'),'-q',
                 str(asset/'tests/native/test_native_qualification.py')+'::'+name]
        job=Job();start=time.monotonic();timed_out=False
        try:
            with (out/'console.log').open('x',encoding='utf-8') as console:
                process=subprocess.Popen(command,cwd=runtime if identity=='W06' else different,env=env,stdout=console,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
                job.assign(process)
                try:process.wait(timeout=min(300.,remaining))
                except subprocess.TimeoutExpired:timed_out=True;job.stop();process.wait(timeout=15)
        finally:job.close()
        wall=time.monotonic()-start;elapsed+=wall
        target=output/identity;target.mkdir()
        for path in out.iterdir():
            if path.is_file():shutil.copyfile(path,target/path.name)
        row=dict(id=identity,exit_code=process.returncode,status='TIMEOUT' if timed_out else 'PASS' if process.returncode==0 else 'FAIL',wall_s=wall,external_limit_s=min(300.,remaining),cwd=str(runtime if identity=='W06' else different),output=str(out))
        receipt['jobs'].append(row);receipt['native_total_elapsed_s']=elapsed
        (output/'installed_execution.json').write_text(json.dumps(receipt,indent=2),encoding='utf-8');print(json.dumps(row),flush=True)
    drift=[name for name,value in protected.items() if not (runtime/name).is_file() or digest(runtime/name)!=value]
    actual=read(output/'W06/case1_evaluation.json')['actual'];reference=read(asset/'results/industrial_kitting/final_v1_ga_seed7_budget100.json')['optimization_result']['best_evaluation']
    receipt.update(protected_input_drift=drift,full_reference_equal=actual==reference,differing_evaluation_keys=sorted(k for k in set(actual)|set(reference) if actual.get(k)!=reference.get(k)))
    (output/'installed_execution.json').write_text(json.dumps(receipt,indent=2),encoding='utf-8')
    assert not drift and actual==reference and all(row['status']=='PASS' for row in receipt['jobs'])
    print(json.dumps(dict(output=str(output),passed=True,full_reference_equal=True,protected_input_drift=drift)))


if __name__=='__main__':main()
