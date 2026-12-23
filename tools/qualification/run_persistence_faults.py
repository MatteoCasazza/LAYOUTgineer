"""Bounded process termination against NEW local IO fixtures only (Windows)."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]


def child(directory,stage,implementation):
    directory=Path(directory).resolve()
    forbidden=[ROOT.parent/'thesis',Path.home()/'Downloads']
    def within(path,root):
        return path==root or root in path.parents
    def audit(event,args):
        if event in ('socket.connect','socket.getaddrinfo','subprocess.Popen','os.system'):
            raise RuntimeError('No network or nested process in persistence fixture')
        if event=='open':
            value,mode,flags=args
            if not isinstance(value,(str,bytes,os.PathLike)):return
            target=Path(os.fsdecode(value)).resolve()
            if any(within(target,p) for p in forbidden):raise PermissionError('Historical root denied')
            if flags & (os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND) and not within(target,directory):
                raise PermissionError('Write outside owned fault directory denied')
        if event in ('os.rename','os.remove','os.mkdir','os.link','os.symlink'):
            values=args[:2] if event in ('os.rename','os.link','os.symlink') else args[:1]
            for value in values:
                if isinstance(value,(str,bytes,os.PathLike)) and not within(Path(os.fsdecode(value)).resolve(),directory):
                    raise PermissionError('Mutation outside owned fault directory denied')
    sys.addaudithook(audit)
    sys.path[:]=[p for p in sys.path if p and not any(within(Path(p).resolve(),root) for root in forbidden)]
    sys.path.insert(0,str(ROOT/'src'))
    if implementation=='current':
        from thesis.persistence.atomic_io import atomic_bytes
    else:
        import tempfile
        scope=dict(os=os,Path=Path,tempfile=tempfile)
        fixture=json.loads((ROOT/'tests/fixtures/persistence/baseline_77829ee.json').read_text('utf-8'))
        exec(fixture['modules']['boundary_v2']['functions']['_atomic'],scope)
        atomic_bytes=scope['_atomic']
    deadline=time.monotonic()+15
    while not (directory/'GO').exists():
        if time.monotonic()>deadline:raise TimeoutError('Parent did not assign owned job')
        time.sleep(.01)
    def pause():
        (directory/'READY').write_text(stage,encoding='utf-8')
        while True:time.sleep(.05)
    callback=pause if stage=='after_fsync' else None
    if stage=='after_replace':
        replace=os.replace
        def publish(source,target):replace(source,target);pause()
        os.replace=publish
    atomic_bytes(directory/'manifest.json',b'{"new":true}',callback)
    raise AssertionError('Expected parent-owned termination')


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--child',nargs=3,metavar=('DIRECTORY','STAGE','IMPLEMENTATION'))
    args=parser.parse_args(argv)
    if args.child:return child(*args.child)
    if os.name!='nt':parser.error('Qualification uses existing Windows Job Objects')
    from run_native import Job  # class only; no native controller entry point
    output=(args.output or ROOT/'outputs/phase4c2'/('process_faults_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))).resolve()
    if not output.is_relative_to(ROOT/'outputs/phase4c2'):parser.error('Use a new dedicated Phase4C2 output directory')
    output.mkdir(parents=True,exist_ok=False)
    rows=[]
    for implementation in ('baseline_77829ee','current'):
        for stage in ('after_fsync','after_replace'):
            directory=output/(implementation+'_'+stage);directory.mkdir();target=directory/'manifest.json'
            target.write_bytes(b'{"old":true}');started=time.monotonic();job=Job();process=None
            row=dict(implementation=implementation,stage=stage,cap_s=15,passed=False)
            with (directory/'console.log').open('x',encoding='utf-8') as console:
                try:
                    process=subprocess.Popen([sys.executable,'-I','-B',str(Path(__file__).resolve()),'--child',str(directory),stage,implementation],
                        cwd=directory,stdout=console,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
                    job.assign(process);(directory/'GO').write_bytes(b'')
                    while not (directory/'READY').exists():
                        if process.poll() is not None:raise RuntimeError('Fixture exited before termination point')
                        if time.monotonic()-started>15:raise TimeoutError('Fault fixture deadline')
                        time.sleep(.02)
                    job.stop();process.wait(timeout=5)
                    raw=target.read_bytes();temps=list(directory.glob('*.tmp'))
                    expected=b'{"old":true}' if stage=='after_fsync' else b'{"new":true}'
                    assert raw==expected and json.loads(raw)
                    assert len(temps)==(1 if stage=='after_fsync' else 0)
                    row.update(passed=True,exit_code=process.returncode,
                        manifest_sha256=hashlib.sha256(raw).hexdigest(),orphan_temps=len(temps))
                except Exception as exc:
                    row.update(error=type(exc).__name__+': '+str(exc))
                finally:
                    if process is not None and process.poll() is None:job.stop();process.wait(timeout=5)
                    job.close();row['wall_s']=time.monotonic()-started
            rows.append(row)
    result=dict(scope='owned local NTFS process termination; no native/API/campaign',python=sys.version.split()[0],
                tests=rows,passed=all(row['passed'] for row in rows),power_failure_qualified=False)
    (output/'receipt.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(dict(output=str(output),passed=result['passed'])))
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
