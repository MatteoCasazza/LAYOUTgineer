"""Per-file technical payload inventory; never grants redistribution permission."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tarfile
import zipfile

ROOT = Path(__file__).resolve().parents[2]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--wheel', type=Path, required=True)
    p.add_argument('--sdist', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    output = args.output.resolve()
    if output != ROOT / 'docs/release/SHARING_INVENTORY.json':
        p.error('Only the current release inventory path is supported; no scientific manifest is touched')
    tracked = set(subprocess.check_output(['git', 'ls-files', '-z'], cwd=ROOT).decode().split('\0')) - {''}
    new = set(subprocess.check_output(['git', 'ls-files', '--others', '--exclude-standard', '-z'], cwd=ROOT).decode().split('\0')) - {''}
    with zipfile.ZipFile(args.wheel) as z:
        packaged = set()
        for name in z.namelist():
            if name.startswith('layoutgineer/_runtime/'):
                packaged.add(name.removeprefix('layoutgineer/_runtime/'))
            elif name.startswith('layoutgineer/_data/'):
                packaged.add('config/' + Path(name).name)
            elif name.startswith(('layoutgineer/', 'thesis/')):
                packaged.add('src/' + name)
    with tarfile.open(args.sdist) as t:
        source = {'/'.join(Path(n).parts[1:]) for n in t.getnames()}
    files = []
    for name in sorted(tracked | new):
        path = ROOT / name
        if path.resolve() == output or not path.is_file():
            continue
        data = path.read_bytes()
        role = ('source' if name.startswith(('src/', 'scripts/')) else
                'test_or_fixture' if name.startswith('tests/') else
                'tool_or_example' if name.startswith(('tools/', 'examples/')) else
                'configuration' if name.startswith('config/') else 'documentation_or_project_metadata')
        files.append(dict(path=name, bytes=len(data), sha256=hashlib.sha256(data).hexdigest(),
                          role=role, tracked_at_inventory=name in tracked,
                          in_qualified_wheel=name in packaged, in_qualified_sdist=name in source,
                          disposition='CONDITIONAL_ONLY_RIGHTS_NOTICE_PRIVACY_IDENTITY_APPROVAL_PENDING'))
    payload = dict(schema='layoutgineer_private_sharing_inventory_v1', basis_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        approved_for_sharing=False, reason='Ownership/upstream notice and selected history/identity policy unresolved; technical membership is not permission.',
        files=files, file_count=len(files), logical_bytes_excluding_this_inventory=sum(f['bytes'] for f in files),
        self_reference_exclusion='This generated inventory is intentionally not self-hashed. Regenerate after candidate changes.',
        excluded_roots=['assets/','src/thesis/models/','external/','results/','logs/','artifacts/','private/','archive/','outputs/','build/','dist/','.git/'],
        excluded_patterns=['.env','.env.*','API_KEY.sh','*.pem','*.key','*.p12','*.pfx','private participant data','private session archives','unapproved render/video media'],
        notes=['No file has unconditional sharing clearance through this inventory.','Ignored metadata inventory and all-reachable-history scan are retained locally under outputs/phase4f/.','A current-tree allowlist does not exclude historical Git blobs from a push.','Historical reports and generated evidence remain preserved; packaging absence does not prove they are unused by research tests.'])
    output.write_text(json.dumps(payload,indent=2),encoding='utf-8',newline='\n')
    print(json.dumps(dict(files=len(files),logical_bytes=payload['logical_bytes_excluding_this_inventory'],approved_for_sharing=False)))


if __name__ == '__main__':
    main()
