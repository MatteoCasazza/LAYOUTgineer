"""Content hashes, not authentication or proof of experimental execution."""
import hashlib
from pathlib import Path

def file_sha256(path):
    digest=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda:stream.read(1048576),b''):digest.update(block)
    return digest.hexdigest()
