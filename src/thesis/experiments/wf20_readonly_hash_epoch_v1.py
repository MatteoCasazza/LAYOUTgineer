"""Ephemeral SHA256 memo for explicitly read-only audit calls.

Every distinct file is hashed on first use and fully rehashed before any audit
result is returned. No stat/mtime trust, persistent cache, cached namespace or
use across a physical evaluation/write. Nested audit calls share one epoch.
"""
import contextlib
import contextvars
import functools
import hashlib
import os
import sys
from pathlib import Path
from unittest.mock import patch

VERSION = "WF20_readonly_hash_epoch_v1"
_CURRENT = contextvars.ContextVar("wf20_readonly_hash_epoch", default=None)

def direct_sha(path):
    value = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            value.update(block)
    return value.hexdigest()

class FileHashEpoch:
    def __init__(self):
        self.files = {}
        self.requests = 0
        self.final_rehashes = 0
        self.closed = False

    def sha(self, path):
        # Aliases imported during an epoch may outlive it; they must fall back
        # to a real read, including in threads with a different context.
        if self.closed or _CURRENT.get() is not self:
            return direct_sha(path)
        self.requests += 1
        key = os.path.abspath(os.fspath(path))
        if key not in self.files:
            self.files[key] = direct_sha(key)
        return self.files[key]

    def close(self):
        self.closed = True
        for path, expected in self.files.items():
            actual = direct_sha(path)
            self.final_rehashes += 1
            if actual != expected:
                raise ValueError("file_changed_during_readonly_audit:" + path)

@contextlib.contextmanager
def epoch(pure_functions):
    current = _CURRENT.get()
    if current is not None:
        yield current
        return
    memo = FileHashEpoch()
    token = _CURRENT.set(memo)
    try:
        with contextlib.ExitStack() as stack:
            # Only the explicit pure file-hash implementations and aliases of
            # those same function objects. Never replace a claims-aware lambda.
            for module in list(sys.modules.values()):
                if module is None:
                    continue
                value = vars(module).get("sha")
                if any(value is fn for fn in pure_functions):
                    stack.enter_context(patch.object(module, "sha", memo.sha))
            yield memo
            memo.close()  # A changed/deleted file invalidates the whole result.
    finally:
        _CURRENT.reset(token)

def readonly(function, pure_functions):
    @functools.wraps(function)
    def audited(*args, **kwargs):
        with epoch(pure_functions):
            result = function(*args, **kwargs)
        return result
    return audited
