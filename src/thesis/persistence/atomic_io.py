"""Separate atomic publication contracts retained from their versioned callers.

Same-directory temporary files; fsync file, close, then replace. No directory
fsync/power-loss, multi-file transaction, network-filesystem or physics guarantee.
"""
import json
import os
from pathlib import Path
import tempfile
import time
from .serialization import canonical_json_bytes as encode

DELAYS=(.005,.01,.02,.04,.08,.1,.1,.1,.1,.1,.1,.1)
ACCESS_CONFLICTS=frozenset((5,32,33))

def atomic_bytes(path,data,before_replace=None):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True);temporary=None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent,prefix=path.name+'.',suffix='.tmp',delete=False) as stream:
            temporary=Path(stream.name);stream.write(data);stream.flush();os.fsync(stream.fileno())
        if before_replace:before_replace()
        os.replace(temporary,path)
    finally:
        if temporary is not None and temporary.exists():temporary.unlink()


def atomic_json_windows_v2(path,data,*,delays=DELAYS,sleep=time.sleep,on_retry=None):
    """Serialize/fsync once; retry ONLY os.replace's Windows 5/32/33.

    ACL denial also returns 5: the fixed finite bound makes it fail visibly.
    Opening, writing, fsync, serialization and unrelated errors never retry.
    """
    path=Path(path);raw=encode(data)+b'\n';temporary=None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent,prefix=path.name+'.',suffix='.tmp',delete=False) as stream:
            temporary=Path(stream.name);stream.write(raw);stream.flush();os.fsync(stream.fileno())
        for attempt in range(len(delays)+1):
            try:os.replace(temporary,path);return
            except OSError as exc:
                if os.name!='nt' or getattr(exc,'winerror',None) not in ACCESS_CONFLICTS or attempt==len(delays):raise
                if on_retry:on_retry(attempt+1,exc)
                sleep(delays[attempt])
    finally:
        if temporary is not None and temporary.exists():temporary.unlink()


def read_json_windows_v2(path,*,delays=DELAYS,sleep=time.sleep):
    """Optional monitor reader: bounded sharing-conflict retries, strict JSON."""
    for attempt in range(len(delays)+1):
        try:raw=Path(path).read_bytes()
        except OSError as exc:
            if os.name!='nt' or getattr(exc,'winerror',None) not in ACCESS_CONFLICTS or attempt==len(delays):raise
            sleep(delays[attempt]);continue
        return json.loads(raw)


def atomic_text_json_v1(path, envelope):
    """Finite compact insertion-order text JSON; caller creates the parent."""
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                          prefix=path.name+'.', suffix='.tmp', delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(envelope, stream, allow_nan=False, separators=(',',':'))
            stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if temporary is not None and temporary.exists(): temporary.unlink()


def atomic_result_json(output_path, payload):
    """Publish a complete JSON snapshot; failed writes preserve the old file."""
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=output_path.parent,
            prefix=f".{output_path.name}.", suffix=".tmp", delete=False,
        ) as handle:
            temporary = Path(handle.name)
            json.dump(payload, handle, indent=2)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, output_path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
