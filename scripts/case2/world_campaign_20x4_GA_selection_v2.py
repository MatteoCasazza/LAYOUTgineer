"""Opt-in WF20 GA strategy v2; original WF20 and WN10S3 remain immutable.

Default is fitness_tournament. Uniform selection requires an explicit config.
Only a new root can use this version; existing v1 roots retain their runner.
"""
import argparse,json,sys
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_campaign_20x4_v1 as previous
from thesis.experiments import ga_selection_configurable_v2 as ga
VERSION='case2_normalized_20x4_GA_selection_v2'
DEFAULT=ROOT/'results/case2/wf20_ga_options_v2'
old=previous.old;read,unseal,sha=previous.read,previous.unseal,previous.sha
_BASE_HASHCODE=previous.hashcode

def hashcode():
    values=_BASE_HASHCODE()
    for p in (Path(__file__),ROOT/'src/thesis/experiments/ga_case1_configurable_v1.py'):
        values[str(p.resolve())]=sha(p)
    return values

@contextmanager
def scope():
    with patch.object(old,'ga',ga),patch.multiple(previous,VERSION=VERSION,DEFAULT=DEFAULT,hashcode=hashcode):yield

def prepare(root,technical=False,*,ga_config=None):
    config=ga.Config(**vars(ga_config)) if ga_config is not None else ga.Config()
    with scope():return previous.prepare(root,technical=technical,ga_config=config)
def verify(root):
    with scope():return previous.verify(root)
def status(root):
    with scope():return previous.status(root)
def review(root):
    with scope():return previous.review(root)
def resume(root,method,**kwargs):
    with scope():return previous.resume(root,method,**kwargs)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','status','review','resume'));p.add_argument('--root',type=Path,default=DEFAULT);p.add_argument('--method',choices=old.METHODS);p.add_argument('--through',type=int,default=19);p.add_argument('--execute',action='store_true');p.add_argument('--ga-config',type=Path);a=p.parse_args()
    if a.ga_config and a.mode!='prepare':p.error('--ga-config is preparation-only; resume uses the frozen manifest')
    with old.physical.source.previous.prior.previous.frozen.integrity_cache():
        if a.mode=='prepare':prepare(a.root,ga_config=ga.Config(**read(a.ga_config)) if a.ga_config else None);v=status(a.root)
        elif a.mode=='verify':verify(a.root);v=status(a.root)
        elif a.mode=='status':verify(a.root);v=status(a.root)
        elif a.mode=='review':v=review(a.root)
        else:v=resume(a.root,a.method,through=a.through,execute=a.execute)
    print(json.dumps(v,indent=2))
if __name__=='__main__':main()
