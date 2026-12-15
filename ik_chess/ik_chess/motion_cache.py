"""Motion cache (#367): an exact, persistent lookup table in front of the planner's IK path solver. Design: docs/MOTION_CACHE.md.

`ik_path(pts, yaws, tilts, q_seed, adapt)` is a PURE function of its arguments and the arm's kinematics: it never looks at a piece, the board or the clearance. So its result is cached under a
key that holds EVERY input of that function plus a fingerprint of the kinematics and of the solver code. A key that differs in any bit is a miss, never a hit. Nothing about clearance is cached:
the planner's own checks (`check`, MIN_CLEAR 0.6 mm) still run on every returned path, against the real positions.

Covered: `Motion.ik_path`, and the direct `Kin.solve` calls of `Motion.reachable` and `Skills.ready_pose` (a per-solve memo, same exactness). motion.py is not edited.

Opt-in, three ways (nothing changes unless you ask):
  * `MOTION_CACHE=1 python -m ik_chess.motion_cache SCRIPT.py args...` or `... -m pytest args...` runs a script / module with the cache enabled (scorecard, demo recorders, CI reruns);
  * `from ik_chess import motion_cache; motion_cache.enable()` in code (`disable()` undoes it);
  * `CachedSkills(w, k, cache=Store(dir))` for an explicit instance.
Cache files live outside git: $MOTION_CACHE_DIR, default ~/.cache/claude-scratch/motion_cache/ (one SQLite file per kinematics + code fingerprint)."""
from __future__ import annotations

import hashlib
import inspect
import os
import pickle
import sqlite3
import sys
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


_ORIG: dict = {}
_DEFAULT: Store | None = None
_PASS = "_mc_in"


def default_store() -> Store:
    global _DEFAULT
    if _DEFAULT is None:
        _DEFAULT = Store()
    return _DEFAULT


def _ctx(self):
    """(store, fingerprint) of this planner instance; the code version is computed once per instance."""
    mc = self.__dict__.get("mc")
    if mc is None:
        mc = self.__dict__["mc"] = default_store()
    cv = self.__dict__.get("_code_v")
    if cv is None:
        cv = self.__dict__["_code_v"] = solver_code_version()
    st = self.__dict__.setdefault("mc_stats", {"hit": 0, "miss": 0})
    return mc, _h(cv, kin_fingerprint(self.kin)), st


def _guarded(self, name, fn):
    """Run fn() with the re-entry flag set, so the memo of an outer layer (CachedSkills over an enabled class) is not applied twice."""
    self.__dict__[_PASS] = name
    try:
        return fn()
    finally:
        self.__dict__.pop(_PASS, None)


def _ik_path(self, orig, pts, yaws, tilts, q_seed, adapt=False):
    if self.__dict__.get(_PASS) == "ik_path":
        return orig(self, pts, yaws, tilts, q_seed, adapt)
    mc, fp, st = _ctx(self)
    key = ik_key(pts, yaws, tilts, q_seed, adapt)
    ok, v = mc.get(fp, key)
    if ok:
        st["hit"] += 1
        res, calls = v
        self.stats["ik_calls"] += calls
        return None if res is None else [np.array(q) for q in res]
    st["miss"] += 1
    c0 = self.stats["ik_calls"]
    res = _guarded(self, "ik_path", lambda: orig(self, pts, yaws, tilts, q_seed, adapt))
    mc.put(fp, key, (None if res is None else [np.array(q) for q in res], self.stats["ik_calls"] - c0))
    return res


def _with_solve_memo(self, name, orig, *a, **kw):
    """reachable / ready_pose call Kin.solve directly (a few hundred solves, no ik_path): route the solver through an exact per-solve memo for the duration of the call."""
    if self.__dict__.get(_PASS) == name:
        return orig(self, *a, **kw)
    mc, fp, st = _ctx(self)
    kin = self.kin
    base = type(kin).solve

    def solve(p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        key = "s" + _h(np.asarray(p, float).tobytes(), float(yaw_j), float(tilt_deg), np.asarray(q0, float).tobytes(), iters, tol)
        ok, v = mc.get(fp, key)
        if ok:
            st["hit"] += 1
            return np.array(v[0]), v[1], v[2], v[3]
        st["miss"] += 1
        r = base(kin, p, yaw_j, tilt_deg, q0, iters, tol)
        mc.put(fp, key, (np.array(r[0]), r[1], r[2], r[3]))
        return r
    kin.__dict__["solve"] = solve
    try:
        return _guarded(self, name, lambda: orig(self, *a, **kw))
    finally:
        kin.__dict__.pop("solve", None)


def _wrap(name, orig):
    if name == "ik_path":
        def f(self, pts, yaws, tilts, q_seed, adapt=False):
            return _ik_path(self, orig, pts, yaws, tilts, q_seed, adapt)
    else:
        def f(self, *a, **kw):
            return _with_solve_memo(self, name, orig, *a, **kw)
    f.__name__, f.__doc__ = name, orig.__doc__
    return f


_TARGETS = (("Motion", "ik_path"), ("Motion", "reachable"), ("Skills", "ready_pose"))


def enable(store: Store | None = None):
    """Memoise ik_path, reachable and ready_pose for EVERY Motion / Skills in this process (undo with disable())."""
    global _DEFAULT
    if store is not None:
        _DEFAULT = store
    for cn, name in _TARGETS:
        cls = getattr(_motion, cn)
        if (cn, name) not in _ORIG:
            _ORIG[(cn, name)] = cls.__dict__[name]
            setattr(cls, name, _wrap(name, cls.__dict__[name]))


def disable():
    for (cn, name), f in list(_ORIG.items()):
        setattr(getattr(_motion, cn), name, f)
    _ORIG.clear()


def is_enabled() -> bool:
    return bool(_ORIG)


def summary() -> str:
    s = default_store()
    return f"motion cache: {s.hits} hits, {s.misses} misses, {s.puts} new entries in {s.root}"


class CachedSkills(_motion.Skills):
    """Skills with the exact lookups on this instance only (the class methods are not patched). `self.mc_stats` counts hits and misses."""

    def __init__(self, *a, cache: Store | None = None, **kw):
        super().__init__(*a, **kw)
        self.mc = cache if cache is not None else Store()
        self._code_v = solver_code_version()
        self.mc_stats = {"hit": 0, "miss": 0}

    def ik_path(self, pts, yaws, tilts, q_seed, adapt=False):
        return _ik_path(self, super().ik_path.__func__, pts, yaws, tilts, q_seed, adapt)

    def reachable(self, xy, name):
        return _with_solve_memo(self, "reachable", _motion.Motion.__dict__["reachable"] if not is_enabled() else _ORIG[("Motion", "reachable")], xy, name)

    def ready_pose(self):
        return _with_solve_memo(self, "ready_pose", _motion.Skills.__dict__["ready_pose"] if not is_enabled() else _ORIG[("Skills", "ready_pose")])


def _main(argv):
    import atexit
    import runpy
    if not argv or argv[0] in ("-h", "--help"):
        print("usage: python -m ik_chess.motion_cache SCRIPT.py [args...]   |   python -m ik_chess.motion_cache -m MODULE [args...]\n(exact IK memo, $MOTION_CACHE_DIR, default ~/.cache/claude-scratch/motion_cache; docs/MOTION_CACHE.md)")
        return 0
    enable()
    if os.environ.get("MOTION_CF_SEED") == "1":          # opt-in algorithm change (default off): seed Kin.solve from the closed form; the cache key changes with it (the solver module is hashed)
        from . import solver_variants
        solver_variants.enable_cf_seed()
    atexit.register(lambda: print(summary(), file=sys.stderr, flush=True))
    if argv[0] == "-m":
        sys.argv = argv[1:]
        runpy.run_module(argv[1], run_name="__main__", alter_sys=True)
    else:
        sys.argv = argv
        runpy.run_path(argv[0], run_name="__main__")
    return 0


if os.environ.get("MOTION_CACHE") == "1" and "pytest" in sys.modules:          # `MOTION_CACHE=1 pytest -p ik_chess.motion_cache`: opt in a whole test run
    enable()

if __name__ == "__main__":
    sys.exit(_main(sys.argv[1:]))
