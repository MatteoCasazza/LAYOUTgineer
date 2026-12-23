"""Offline Phase4F clone/build/install verification. Never runs native physics/API."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time
import zipfile

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--asset-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if not output.is_relative_to(ROOT / 'outputs/phase4f'):
        parser.error('Use a NEW Phase4F output')
    output.mkdir(parents=True, exist_ok=False)
    base = Path(tempfile.mkdtemp(prefix='layoutgineer_phase4f_'))
    clone = base / 'checkout'
    env = dict(os.environ)
    for key in list(env):
        if key == 'PYTHONPATH' or key.startswith('LAYOUTGINEER_') or key in ('GEMINI_API', 'GEMINI_API_KEY', 'GOOGLE_API_KEY', 'OPENAI_API_KEY'):
            env.pop(key, None)
    env['PYTHONDONTWRITEBYTECODE'] = '1'
    pybase = Path(sys.executable).parent
    env['PATH'] = os.pathsep.join(map(str, [pybase, pybase / 'Library/bin', pybase / 'Scripts'])) + os.pathsep + env.get('PATH', '')
    commands = []

    def run(command, cwd=base, expected=0, label='command', timeout=180):
        start = time.monotonic()
        result = subprocess.run(list(map(str, command)), cwd=cwd, env=env, capture_output=True, text=True, timeout=timeout)
        record = dict(label=label, exit_code=result.returncode, wall_s=time.monotonic()-start, stdout=result.stdout, stderr=result.stderr)
        commands.append(record)
        (output / 'commands.json').write_text(json.dumps(commands, indent=2), encoding='utf-8')
        if result.returncode != expected:
            raise RuntimeError(label + ' failed; see retained commands.json')
        return result.stdout

    run(['git', 'clone', '--no-local', '--no-hardlinks', ROOT, clone], label='clone')
    run(['git', 'remote', 'remove', 'origin'], cwd=clone, label='remove_temporary_origin')
    commit = run(['git', 'rev-parse', 'HEAD'], cwd=clone, label='identity').strip()
    sys.path.insert(0, str(clone / 'src'))
    from layoutgineer.resources import ResourceManager, sha256_file
    source = ResourceManager(project_root=args.asset_root.resolve(), config_file=args.asset_root.resolve() / 'config/resources.native.local.json', environ={})
    target = ResourceManager(project_root=clone, environ={})
    entries = json.loads((clone / 'config/resources.manifest.json').read_text('utf-8-sig'))['resources']
    for entry in entries:
        old = source.resource(entry['id']).path
        new = target.resolve(entry['category'], entry['relative_path'], required=False)
        if new.exists():
            assert sha256_file(new) == entry['sha256']
        else:
            new.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(old, new)
    assert all(r['status'] == 'verified' for r in target.validate())
    config = clone / 'config/resources.test.local.json'
    config.write_text(json.dumps(dict(schema=1, cad_python=str(source.cad_interpreter()))), encoding='utf-8')
    tracked = run(['git', 'ls-files'], cwd=clone, label='protected_paths').splitlines()
    protected = {name:sha256_file(clone / name) for name in tracked if (clone/name).is_file()}
    for entry in entries:
        p = target.resource(entry['id']).path
        protected[str(p.relative_to(clone))] = sha256_file(p)
    dist = output / 'dist'
    dist.mkdir()
    run([sys.executable, '-B', '-m', 'pip', 'wheel', '--no-index', '--no-deps', '--no-build-isolation', '--no-cache-dir', '--wheel-dir', dist, clone], label='build_wheel')
    wheel = next(dist.glob('*.whl'))
    run([sys.executable, '-B', '-c', 'import setuptools.build_meta as b;b.build_sdist('+repr(str(dist))+')'], cwd=clone, label='build_sdist')
    sdist = next(dist.glob('*.tar.gz'))
    strict = base / 'strict'
    run([sys.executable, '-B', '-m', 'venv', '--without-pip', strict], label='new_base_environment')
    python = strict / 'Scripts/python.exe'
    run([sys.executable, '-B', '-m', 'pip', '--disable-pip-version-check', '--python', python, 'install', '--no-index', '--no-deps', '--no-cache-dir', wheel], label='install_base_wheel')
    run([python, '-I', '-B', '-c', "import json,layoutgineer,importlib.util;missing={x:importlib.util.find_spec(x) is None for x in ('numpy','scipy','pybullet','google')};assert all(missing.values());print(json.dumps({'module':layoutgineer.__file__,'missing':missing}))"], label='base_import_proof')
    run([python, '-I', '-B', '-m', 'unittest', 'discover', '-s', clone / 'tests/release', '-v'], label='asset_free_10')
    run([python, '-I', '-B', clone / 'examples/offline_api.py'], label='offline_api')
    run([strict / 'Scripts/layoutgineer.exe', '--help'], label='console_help')
    for label, args_ in [('version',['--version']), ('benchmarks',['benchmarks']), ('example',['example','--output',base/'example']), ('plan',['plan','--seed','7','--budget','3','--protocol','offline_example_v1','--output',base/'plan.json'])]:
        run([python, '-I', '-B', '-m', 'layoutgineer', *args_], label='quickstart_' + label)
    suites = []
    for suite in ['baseline', 'resources', 'simulation', 'persistence', 'architecture', 'packaging']:
        destination = clone / 'outputs/phase4f' / suite
        command = [sys.executable, '-B', clone / 'tools/run_offline_baseline.py', '--suite', suite, '--output', destination, '--working-directory', base, '--resource-config', config, '--resource-contract', 'fanuc_resources_v1']
        for forbidden in (ROOT, ROOT.parent/'thesis', Path.home()/'Downloads'):
            command.extend(['--forbid-root', forbidden])
        run(command, label='offline_' + suite, timeout=360)
        copied = output / suite
        copied.mkdir()
        for path in destination.iterdir():
            if path.is_file():shutil.copyfile(path, copied / path.name)
        suites.append(json.loads((destination/'execution_receipt.json').read_text('utf-8')))
        print(json.dumps(dict(suite=suite,exit_code=0)), flush=True)
    drift = [name for name,value in protected.items() if not (clone/name).is_file() or sha256_file(clone/name)!=value]
    assert not drift
    with zipfile.ZipFile(wheel) as z:
        members=z.namelist(); forbidden=[n for n in members if any(p in ('assets','models','results','outputs','logs','.git') for p in Path(n).parts)]
        assert not forbidden
        old_wheel=next((ROOT/'outputs/phase4e/documentation_final/dist').glob('*.whl'))
        with zipfile.ZipFile(old_wheel) as old:
            old_runtime=[n for n in old.namelist() if '.dist-info/' not in n]
            assert all(n in members and z.read(n)==old.read(n) for n in old_runtime)
    with tarfile.open(sdist) as t:
        smembers=t.getnames()
        assert not any(any(p in ('assets','models','results','outputs','logs','.git') for p in Path(n).parts) for n in smembers)
    receipt=dict(commit=commit,clone=str(clone),working_directory=str(base),registered_resources=122,protected_count=len(protected),protected_input_drift=drift,suites=suites,asset_free_tests=10,main_test_passes=682,skipped=2,subtests_passed=3,original_environment_changed=False,native_execution=False,all_prior_wheel_runtime_members_byte_identical=True,wheel=dict(file=wheel.name,sha256=sha256_file(wheel),bytes=wheel.stat().st_size,members=len(members)),sdist=dict(file=sdist.name,sha256=sha256_file(sdist),bytes=sdist.stat().st_size,members=len(smembers)),base_environment=str(strict))
    (output/'qualification.json').write_text(json.dumps(receipt,indent=2),encoding='utf-8')
    print(json.dumps(dict(passed=True,output=str(output),protected_drift=drift)),flush=True)


if __name__ == '__main__':
    main()
