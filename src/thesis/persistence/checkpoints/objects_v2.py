"""Case2 v2 object layout and immutable hard-link publication, unchanged.

This is not the WF20 sealed-record/retention contract. Do not use replacement
writes, silently repair corrupted objects or prune unreferenced evidence here.
"""
import hashlib
import os
from pathlib import Path
import re
import tempfile
from ..serialization import canonical_json_bytes as _encode
from ..integrity import file_sha256 as file_sha

def object_path(path,ref):
    digest=ref.get('sha256','')
    if not re.fullmatch('[0-9a-f]{64}',digest):raise ValueError('evidence_digest_invalid')
    root=Path(path).parent/'objects';target=root/(digest+'.json')
    if root.is_symlink() or target.is_symlink():raise ValueError('evidence_symlink_forbidden')
    return target


def verify(path,ref):
    target=object_path(path,ref)
    if not target.is_file():raise ValueError('evidence_missing:'+ref['sha256'])
    if target.stat().st_size!=ref['bytes'] or file_sha(target)!=ref['sha256']:
        raise ValueError('evidence_integrity_mismatch:'+ref['sha256'])
    return target


def put(path,value):
    data=_encode(value);digest=hashlib.sha256(data).hexdigest()
    ref={'sha256':digest,'bytes':len(data)};target=object_path(path,ref)
    target.parent.mkdir(parents=True,exist_ok=True)
    if target.exists():verify(path,ref);return ref
    temporary=None
    try:
        with tempfile.NamedTemporaryFile(dir=target.parent,suffix='.tmp',delete=False) as stream:
            temporary=Path(stream.name);stream.write(data);stream.flush();os.fsync(stream.fileno())
        # Atomic create-if-absent: never replace a published immutable object.
        try:os.link(temporary,target)
        except FileExistsError:verify(path,ref)
    finally:
        if temporary is not None and temporary.exists():temporary.unlink()
    return ref
