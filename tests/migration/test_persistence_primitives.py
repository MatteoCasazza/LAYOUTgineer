"""Byte/state/failure characterization against stdlib-only baseline definitions."""
import hashlib
import json
import os
from pathlib import Path
import random
import re
import tempfile
import time
from types import SimpleNamespace

import pytest
from thesis.persistence import atomic_io as io
from thesis.persistence.integrity import file_sha256
from thesis.persistence.serialization import canonical_json_bytes, encode_rng, restore_rng

FIXTURE=Path(__file__).resolve().parents[1]/'fixtures/persistence/baseline_77829ee.json'


def baseline(key):
    frozen=json.loads(FIXTURE.read_text(encoding='utf-8'))['modules'][key]
    scope=dict(hashlib=hashlib,json=json,os=os,Path=Path,random=random,re=re,
               tempfile=tempfile,time=time,SCHEMA='case2_cycle_boundary_checkpoint_v1',
               DELAYS=io.DELAYS,ACCESS_CONFLICTS=io.ACCESS_CONFLICTS)
    scope['fingerprint']=lambda v:hashlib.sha256(canonical_json_bytes(v)).hexdigest()
    for source in frozen['functions'].values():exec(source,scope)
    return SimpleNamespace(**scope)


@pytest.mark.parametrize('value',[
    None, {'M':None,'A':None,'J':None,'complete':False},
    {'z':-0.0,'a':1.2345678901234567,'text':'café'},
    {'frame':[[1.,0.,0.,0.125],[0.,1.,0.,-0.25],[0.,0.,1.,0.5],[0.,0.,0.,1.]],
     'joints':[0.,-1.57,3.141592653589793]},
    {'tuple':(1,2),'list':[1,2],'schema':'v2','flag':True},
])
def test_canonical_bytes_match_baseline_and_roundtrip(value):
    raw=canonical_json_bytes(value)
    assert raw==baseline('boundary_v2')._encode(value)
    assert json.loads(raw)==json.loads(json.dumps(value))
    assert not raw.endswith(b'\n')


@pytest.mark.parametrize('value',[float('nan'),float('inf'),float('-inf'),object()])
def test_invalid_canonical_data_fails_like_baseline(value):
    with pytest.raises((TypeError,ValueError)) as old:baseline('boundary_v2')._encode(value)
    with pytest.raises(type(old.value)):canonical_json_bytes(value)


@pytest.mark.parametrize('seed',[0,7,987654321])
def test_rng_exact_gaussian_cache_and_stream_after_json(seed):
    source=random.Random(seed);source.random();source.gauss(0,1)
    state=encode_rng(source)
    assert state==baseline('rng').encode_rng(source)
    restored=restore_rng(json.loads(canonical_json_bytes(state)))
    legacy=baseline('rng').restore_rng(state)
    assert restored.getstate()==legacy.getstate()==source.getstate()
    for _ in range(20):
        assert restored.random()==legacy.random()==source.random()
        assert restored.randrange(10001)==legacy.randrange(10001)==source.randrange(10001)
        assert restored.gauss(0,1)==legacy.gauss(0,1)==source.gauss(0,1)


def test_streamed_hash_matches_baseline(tmp_path):
    path=tmp_path/'bytes';path.write_bytes(bytes(range(256))*8193)
    assert file_sha256(path)==baseline('boundary_v2').file_sha(path)==hashlib.sha256(path.read_bytes()).hexdigest()


def test_atomic_bytes_exact_old_output_and_order(tmp_path,monkeypatch):
    events=[];real_fsync=os.fsync;real_replace=os.replace
    def sync(fd):events.append('fsync');return real_fsync(fd)
    def replace(src,dst):
        assert Path(src).parent==Path(dst).parent
        events.append('replace');return real_replace(src,dst)
    with monkeypatch.context() as m:
        m.setattr(os,'fsync',sync);m.setattr(os,'replace',replace)
        for name,write in [('old',baseline('boundary_v2')._atomic),('new',io.atomic_bytes)]:
            write(tmp_path/name/'value',b'{"J":null}',lambda:events.append('callback'))
    assert events==['fsync','callback','replace']*2
    assert (tmp_path/'old/value').read_bytes()==(tmp_path/'new/value').read_bytes()==b'{"J":null}'
    assert not list(tmp_path.rglob('*.tmp'))


@pytest.mark.parametrize('stage',['open','write','flush','fsync','before_replace','replace','after_replace'])
def test_interrupted_atomic_bytes_contract_matches_baseline(tmp_path,monkeypatch,stage):
    real_temp=tempfile.NamedTemporaryFile;real_fsync=os.fsync;real_replace=os.replace
    def failure():raise OSError('injected_'+stage)
    class InterruptedStream:
        def __init__(self,stream):self.stream=stream;self.name=stream.name
        def __enter__(self):self.stream.__enter__();return self
        def __exit__(self,*args):return self.stream.__exit__(*args)
        def write(self,data):
            if stage=='write':self.stream.write(data[:2]);failure()
            return self.stream.write(data)
        def flush(self):
            if stage=='flush':failure()
            return self.stream.flush()
        def fileno(self):return self.stream.fileno()
    def temporary(*args,**kwargs):
        if stage=='open':failure()
        return InterruptedStream(real_temp(*args,**kwargs))
    def sync(fd):
        if stage=='fsync':failure()
        return real_fsync(fd)
    def replace(src,dst):
        if stage=='replace':failure()
        real_replace(src,dst)
        if stage=='after_replace':failure()
    snapshots=[]
    for name,write in [('old',baseline('boundary_v2')._atomic),('new',io.atomic_bytes)]:
        directory=tmp_path/name;directory.mkdir();target=directory/'manifest.json';target.write_bytes(b'{"old":true}')
        with monkeypatch.context() as m:
            m.setattr(tempfile,'NamedTemporaryFile',temporary);m.setattr(os,'fsync',sync);m.setattr(os,'replace',replace)
            with pytest.raises(OSError,match='injected_'):
                write(target,b'{"new":true}',failure if stage=='before_replace' else None)
        snapshots.append(target.read_bytes())
        assert not list(directory.glob('*.tmp'))
    expected=b'{"new":true}' if stage=='after_replace' else b'{"old":true}'
    assert snapshots==[expected,expected]


@pytest.mark.parametrize('code',[5,32,33,112])
def test_windows_replace_retry_policy_matches_baseline(tmp_path,monkeypatch,code):
    observations=[];real_replace=os.replace;real_sync=os.fsync
    for name,write in [('old',baseline('journal').atomic_json),('new',io.atomic_json_windows_v2)]:
        directory=tmp_path/name;directory.mkdir();target=directory/'state.json';target.write_bytes(b'old')
        counts={'replace':0,'fsync':0};waits=[];callbacks=[]
        def replace(src,dst):
            counts['replace']+=1
            if counts['replace']<3:
                exc=OSError('injected_sharing');exc.winerror=code;raise exc
            real_replace(src,dst)
        def sync(fd):counts['fsync']+=1;return real_sync(fd)
        with monkeypatch.context() as m:
            m.setattr(os,'replace',replace);m.setattr(os,'fsync',sync)
            if code in io.ACCESS_CONFLICTS and os.name=='nt':
                write(target,{'J':None},delays=(.01,.02),sleep=waits.append,on_retry=lambda n,e:callbacks.append(n))
            else:
                with pytest.raises(OSError):write(target,{'J':None},delays=(.01,.02),sleep=waits.append)
        observations.append((counts,waits,callbacks,target.read_bytes()))
        assert not list(directory.glob('*.tmp'))
    assert observations[0]==observations[1]
    assert observations[1][0]['fsync']==1
    if code in io.ACCESS_CONFLICTS and os.name=='nt':
        assert observations[1]==({'replace':3,'fsync':1},[.01,.02],[1,2],b'{"J":null}\n')


def test_windows_retry_exhaustion_and_no_parent_creation(tmp_path,monkeypatch):
    target=tmp_path/'state.json';target.write_bytes(b'old');attempts=[];waits=[]
    def replace(*args):
        attempts.append(1);exc=OSError('sharing');exc.winerror=32;raise exc
    with monkeypatch.context() as m:
        m.setattr(os,'replace',replace)
        with pytest.raises(OSError):io.atomic_json_windows_v2(target,{},delays=(.1,.2),sleep=waits.append)
    assert len(attempts)==(3 if os.name=='nt' else 1)
    assert waits==([.1,.2] if os.name=='nt' else [])
    assert target.read_bytes()==b'old' and not list(tmp_path.glob('*.tmp'))
    with pytest.raises(FileNotFoundError):io.atomic_json_windows_v2(tmp_path/'absent/state.json',{})
    assert not (tmp_path/'absent').exists()


def test_reader_corruption_is_not_retried(tmp_path):
    target=tmp_path/'state.json';target.write_bytes(b'{');waits=[]
    for read in (baseline('journal').read_status,io.read_json_windows_v2):
        with pytest.raises(json.JSONDecodeError):read(target,delays=(1,),sleep=waits.append)
    assert not waits
