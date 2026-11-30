"""Motion cache (#367): an exact, persistent lookup table in front of the planner's IK path solver. Design: docs/MOTION_CACHE.md.

`ik_path(pts, yaws, tilts, q_seed, adapt)` is a PURE function of its arguments and the arm's kinematics: it never looks at a piece, the board or the clearance. So its result is cached under a
key that holds EVERY input of that function plus a fingerprint of the kinematics and of the solver code. A key that differs in any bit is a miss, never a hit. Nothing about clearance is cached:
the planner's own checks (`check`, MIN_CLEAR 0.6 mm) still run on every returned path, against the real positions.

`CachedSkills` is a subclass of `Skills` that overrides ONLY `ik_path`. motion.py is not edited.
Cache files live outside git: $MOTION_CACHE_DIR, default ~/.cache/claude-scratch/motion_cache/ (one SQLite file per kinematics + code fingerprint)."""
from __future__ import annotations

import hashlib
import inspect
import os
import pickle
import sqlite3
from pathlib import Path

import numpy as np

from . import arm as _arm
from . import motion as _motion

FORMAT = 1       # bump when the key or value layout changes: old files are never read
DEFAULT_ROOT = Path(os.environ.get("MOTION_CACHE_DIR", Path.home() / ".cache" / "claude-scratch" / "motion_cache"))


def _h(*parts) -> str:
    m = hashlib.sha256()
    for p in parts:
        m.update(p if isinstance(p, bytes) else str(p).encode())
        m.update(b"\x00")
    return m.hexdigest()


def solver_code_version() -> str:
    """Hash of the SOURCE of every function the cached result depends on (the IK path loop, the numeric solver, FK, the optional closed form), the planner constants it reads, and the
    environment switches that change the solver (IK_*). A planner edit that does not touch these keeps the cache; one that does invalidates it."""
    fns = [_motion.Motion.ik_path, _arm.Kin.solve, _arm.Kin.fk, _arm.Kin.tilt_yaw]
    parts = [inspect.getsource(f) for f in fns]
    if _arm.Kin.solve.__module__ != _arm.__name__:             # the closed-form installer replaced solve: hash its module too
        import importlib
        parts.append(inspect.getsource(importlib.import_module(_arm.Kin.solve.__module__)))
    parts.append(repr((_motion.PATH_CLIP,)))
    parts.append(repr(sorted((k, v) for k, v in os.environ.items() if k.startswith("IK_"))))
    return _h(FORMAT, *parts)


_PROBE_Q = np.array([[0.1 * i - 0.3, -0.2 * i + 0.4, 0.3 * i - 0.6, 0.15 * i - 0.5, 0.2 * i - 0.4] for i in range(5)])


def kin_fingerprint(kin) -> str:
    """Hash of the arm's kinematics as the solver sees them: the FK pose of fixed probe configurations (this captures link lengths, joint axes, mounting), the joint limits the solver clips to,
    the pan axis and the rail carriage position. Different arm, board placement, riser or rail station -> different fingerprint."""
    probes = []
    for q in _PROBE_Q:
        p, R = kin.fk(q)
        probes.append(np.concatenate([p, R.ravel()]).tobytes())
    return _h(*probes, _arm.LO.tobytes(), _arm.HI.tobytes(), np.asarray(kin.pan_xy, float).tobytes(), float(kin.rail_x))


class Store:
    """Persistent key -> value table (SQLite, one file per fingerprint) with an in-memory front."""

    def __init__(self, root=None, tag="ik", read_only=False):
        self.root, self.tag, self.read_only = Path(root or DEFAULT_ROOT), tag, read_only
        self._mem, self._db, self.hits, self.misses, self.puts = {}, {}, 0, 0, 0
        self.sl = {}                    # in-memory, diagnostic only: results by seedless key

    def _conn(self, fp):
        c = self._db.get(fp)
        if c is None:
            self.root.mkdir(parents=True, exist_ok=True)
            c = sqlite3.connect(str(self.root / f"{self.tag}_{fp[:24]}.sqlite"), timeout=60, isolation_level=None)       # autocommit: a second Store (another process) can read at once
            c.execute("PRAGMA journal_mode=WAL")
            c.execute("PRAGMA synchronous=OFF")
            c.execute("CREATE TABLE IF NOT EXISTS t (k TEXT PRIMARY KEY, v BLOB)")
            self._db[fp] = c
        return c

    def get(self, fp, key):
        k = (fp, key)
        if k in self._mem:
            self.hits += 1
            return True, self._mem[k]
        if not (self.root / f"{self.tag}_{fp[:24]}.sqlite").exists():
            self.misses += 1
            return False, None
        r = self._conn(fp).execute("SELECT v FROM t WHERE k=?", (key,)).fetchone()
        if r is None:
            self.misses += 1
            return False, None
        v = pickle.loads(r[0])
        self._mem[k] = v
        self.hits += 1
        return True, v

    def put(self, fp, key, val):
        self._mem[(fp, key)] = val
        self.puts += 1
        if not self.read_only:
            c = self._conn(fp)
            c.execute("INSERT OR REPLACE INTO t VALUES (?,?)", (key, pickle.dumps(val, protocol=4)))

    def flush(self):
        for c in self._db.values():
            c.commit()

    def close(self):
        self.flush()
        for c in self._db.values():
            c.close()
        self._db.clear()


def ik_key(pts, yaws, tilts, q_seed, adapt) -> str:
    return _h(np.ascontiguousarray(np.asarray(pts, float)).tobytes(), np.asarray(yaws, float).tobytes(), np.asarray(tilts, float).tobytes(),
              np.asarray(q_seed, float)[:5].tobytes(), bool(adapt))


def ik_key_seedless(pts, yaws, tilts, adapt) -> str:
    return _h(np.ascontiguousarray(np.asarray(pts, float)).tobytes(), np.asarray(yaws, float).tobytes(), np.asarray(tilts, float).tobytes(), bool(adapt))


class CachedSkills(_motion.Skills):
    """Skills with an exact IK-path lookup. `ik_path` returns what the fresh solve returned for the same bits of input (and counts the same `stats["ik_calls"]`), or runs the solve and stores it."""

    def __init__(self, *a, cache: Store | None = None, **kw):
        super().__init__(*a, **kw)
        self.mc = cache if cache is not None else Store()
        self._code_v = solver_code_version()
        self.mc_stats = {"hit": 0, "miss": 0, "same_points_other_seed": 0, "seed_dq_max": []}      # the last two: a diagnostic of how much a seed-only tier could reuse (#367 design note)

    def _mc_fp(self):
        return _h(self._code_v, kin_fingerprint(self.kin))

    def ik_path(self, pts, yaws, tilts, q_seed, adapt=False):
        fp, key = self._mc_fp(), ik_key(pts, yaws, tilts, q_seed, adapt)
        ok, v = self.mc.get(fp, key)
        if ok:
            self.mc_stats["hit"] += 1
            res, calls = v
            self.stats["ik_calls"] += calls
            return None if res is None else [np.array(q) for q in res]
        self.mc_stats["miss"] += 1
        c0 = self.stats["ik_calls"]
        res = super().ik_path(pts, yaws, tilts, q_seed, adapt)
        skey = ik_key_seedless(pts, yaws, tilts, adapt)
        prev = self.mc.sl.get((fp, skey))
        if prev is not None:                       # a miss only because the start seed differs: how far apart are the two solutions?
            self.mc_stats["same_points_other_seed"] += 1
            if (len(prev) == 0) != (res is None) or (res is not None and len(prev) != len(res)):
                self.mc_stats["seed_dq_max"].append(float("inf"))
            elif res is not None:
                self.mc_stats["seed_dq_max"].append(float(max(np.abs(a - b).max() for a, b in zip(prev, res))))
        self.mc.sl[(fp, skey)] = res if res is not None else []
        self.mc.put(fp, key, (None if res is None else [np.array(q) for q in res], self.stats["ik_calls"] - c0))
        return res
