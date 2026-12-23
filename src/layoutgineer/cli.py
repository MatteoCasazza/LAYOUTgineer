"""Offline CLI. Commands never start campaigns, physics or provider requests."""
import argparse
import json
from pathlib import Path
from . import __version__

BENCHMARKS = (
    {"id":"industrial-kitting","name":"Industrial Kitting",
     "qualification":"offline domain and one native reference layout"},
    {"id":"dual-robot-assembly","name":"Dual-Robot Assembly",
     "qualification":"offline contracts and native subsystems; complete cycle unqualified"},
)


def resource_manifest():
    packaged=Path(__file__).parent/'_data/resources.manifest.json'
    if packaged.is_file():return packaged
    checkout=Path(__file__).resolve().parents[2]/'config/resources.manifest.json'
    if checkout.is_file():return checkout
    raise FileNotFoundError('Resource manifest is missing from package/checkout')


def main(argv=None):
    parser=argparse.ArgumentParser(prog='layoutgineer',description=__doc__)
    parser.add_argument('--version',action='version',version=__version__)
    commands=parser.add_subparsers(dest='command',required=True)
    commands.add_parser('benchmarks',help='List benchmarks and actual qualification scope')
    resources=commands.add_parser('resources',help='Verify external asset identities without simulation')
    resources.add_argument('action',choices=['check'])
    resources.add_argument('--config',type=Path)
    resources.add_argument('--group',choices=['case1','case2'])
    args=parser.parse_args(argv)
    if args.command=='benchmarks':
        print(json.dumps({'benchmarks':BENCHMARKS},indent=2));return 0
    try:
        from layoutgineer.resources import ResourceManager
        manager=ResourceManager(config_file=args.config.resolve() if args.config else None,
                                manifest=resource_manifest().resolve())
        rows=manager.validate(args.group)
    except (ValueError,OSError) as exc:
        parser.exit(2,str(exc)+'\n')
    print(json.dumps({'resources':rows},indent=2))
    return 0 if all(row['status']=='verified' for row in rows) else 1


if __name__=='__main__':raise SystemExit(main())
