"""Sharing the cameras between the live view (live_view.py) and the runs that need them (run.py, yolo_pieces.py, ...).

A V4L2 camera can be open in one program at a time. A run takes the cameras with `cameras_for_run()`: it writes LOCK
(its pid) and, if a live view is running (LIVE_PID names a live process), waits until the live view has released them
(PAUSED appears, at most `wait_s`). The live view polls LOCK; while it names a live process it keeps the cameras
closed; when LOCK goes away (or its owner died), it reopens them. During the run the session's Recorder writes the
same preview_<cam>.jpg files, so the browser view keeps going.

All files live next to the previews (chess-bot/calib/photos, served at http://127.0.0.1:8765/live.html).
"""
from __future__ import annotations

import contextlib
import os
import time
from pathlib import Path

PREVIEW_DIR = Path.home() / "Desktop/chess/chess-bot/calib/photos"
LOCK = PREVIEW_DIR / ".cameras_in_use"      # pid of the run that holds the cameras
LIVE_PID = PREVIEW_DIR / ".live_view.pid"    # pid of the running live view
PAUSED = PREVIEW_DIR / ".live_view.paused"   # the live view has released the cameras (contains its pid)


def pid_alive(pid) -> bool:
    try:
        os.kill(int(pid), 0)
        return True
    except (ValueError, ProcessLookupError):
        return False
    except PermissionError:
        return True


def _read_pid(p: Path):
    try:
        return int(p.read_text().split()[0])
    except (OSError, ValueError, IndexError):
        return None


def run_holds_cameras() -> bool:
    """For the live view: does a living run hold the cameras? (A stale lock of a crashed run counts as free.)"""
    pid = _read_pid(LOCK)
    return pid is not None and pid != os.getpid() and pid_alive(pid)


def live_view_running() -> bool:
    pid = _read_pid(LIVE_PID)
    return pid is not None and pid != os.getpid() and pid_alive(pid)


_depth = 0


@contextlib.contextmanager
def cameras_for_run(wait_s=5.0, out=print):
    """Hold the cameras for this process (re-entrant). Pauses a running live view first; resumes it on exit."""
    global _depth
    _depth += 1
    try:
        if _depth == 1:
            PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
            LOCK.write_text(f"{os.getpid()}\n")
            if live_view_running():
                t0 = time.time()
                while not (_read_pid(PAUSED) == _read_pid(LIVE_PID)) and time.time() - t0 < wait_s:
                    time.sleep(0.1)
                if _read_pid(PAUSED) == _read_pid(LIVE_PID):
                    out("live view paused while this run uses the cameras")
                else:
                    out("WARNING: the live view did not release the cameras within "
                        f"{wait_s:.0f} s; stop it (Ctrl-C in its tab) if a camera fails to open")
        yield
    finally:
        _depth -= 1
        if _depth == 0 and _read_pid(LOCK) == os.getpid():
            try:
                LOCK.unlink()
            except OSError:
                pass
