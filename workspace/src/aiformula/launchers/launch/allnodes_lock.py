"""Hold one native allnodes session and publish its PID for the UDP handoff."""

import atexit
import fcntl
import os
from pathlib import Path


def acquire_allnodes_lock(_context):
    path = Path.home() / ".local" / "state" / "aiformula" / "allnodes.lock"
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    stream = path.open("a+", encoding="ascii")
    try:
        fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        try:
            stream.seek(0)
            owner = stream.read(32).strip()
        finally:
            stream.close()
        detail = f" (PID {owner})" if owner.isdecimal() else ""
        raise RuntimeError(f"allnodes is already running{detail}. Close the first launch before retrying.") from None
    try:
        stream.seek(0)
        stream.truncate()
        stream.write(f"{os.getpid()}\n")
        stream.flush()
    except OSError:
        stream.close()
        raise
    atexit.register(stream.close)
    return []
