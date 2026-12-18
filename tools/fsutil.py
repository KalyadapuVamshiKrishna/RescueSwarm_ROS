"""Small file helpers so several sim runs can share generated/ safely (runner/batch.py).

- write_if_changed: rewrite a file only when its content differs, through a temporary file
  and an atomic rename, so a Gazebo that is reading it never sees half a file.
- gen_lock: one process at a time in the generators (a cross-process file lock).
"""
import contextlib
import fcntl
import os
import tempfile
from pathlib import Path


def write_if_changed(path, data):
    """Write text or bytes to path unless it already holds exactly that. True if written."""
    path = Path(path)
    raw = data.encode() if isinstance(data, str) else data
    if path.exists() and path.read_bytes() == raw:
        return False
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}.")
    with os.fdopen(fd, "wb") as f:
        f.write(raw)
    os.replace(tmp, path)
    return True


@contextlib.contextmanager
def gen_lock(root):
    """Hold <root>/generated/.gen.lock while generating (blocks other runs' generators)."""
    lock = Path(root) / "generated" / ".gen.lock"
    lock.parent.mkdir(parents=True, exist_ok=True)
    with open(lock, "w") as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(f, fcntl.LOCK_UN)
