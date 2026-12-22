"""Shared by the window and the batch: is another simulator open, and closing only what a run started."""
import os
from pathlib import Path
import signal
import time


def other_simulators():
    """Process ids of any Gazebo already running, whoever started it."""
    found = []
    for p in Path('/proc').glob('[0-9]*'):
        try:
            words = (p / 'cmdline').read_bytes().split(b'\0')
        except OSError:
            continue
        if any(w == b'sim' or b'gz sim' in w for w in words) and any(b'gz' in w for w in words):
            found.append(int(p.name))
    return found


def processes_with(partition):
    """Processes started for this run: they all inherit its unique GZ_PARTITION."""
    mark, found = f'GZ_PARTITION={partition}'.encode(), []
    for p in Path('/proc').glob('[0-9]*'):
        try:
            if int(p.name) != os.getpid() and mark in (p / 'environ').read_bytes().split(b'\0'):
                found.append(int(p.name))
        except OSError:
            continue
    return found


def close_run(partition):
    """Close anything this run started that is still alive. Never touches other programs."""
    for sig in (signal.SIGTERM, signal.SIGKILL):
        left = processes_with(partition)
        for pid in left:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        if not left:
            return
        time.sleep(1.5)
