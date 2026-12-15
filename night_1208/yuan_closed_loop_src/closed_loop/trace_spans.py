"""Per-stage spans of a whole game (2026-12-08, Jack: "log all the IK calculations and everything that is factoring into latency as
well as inaccuracy at every single state"). Installed by traced_play_loop.py BEFORE play_loop.py runs; nothing in the loop, the
runner or the game is edited: the functions are wrapped by attribute name (monkeypatching), each wrap in its own try, and a missing
function is listed in the trace's header instead of breaking anything.

Output: ~/Desktop/chess/run_logs/trace/<YYYYmmdd_HHMMSS>_<out name>.jsonl (CHESS_TRACE_DIR to change), one JSON object a line,
flushed at once (the panel's observe.py tails it while the game runs):
  {"ev": "meta", ...}                         the run: argv, pid, mode, what was wrapped and what could not be
  {"ev": "b", "id", "p", "name", "kind", "st", "t0", "a"}         a span began (p: its parent; st: the pipeline state it counts for)
  {"ev": "e", "id", "p", "name", "kind", "st", "t0", "t1", "dur", "ok", "a", "agg", "log", "err"}   ... and ended
  {"ev": "u", "id", "a"}                       new attributes of an open span (the ply's move, the arm move's tries)
  {"ev": "x", "t", "why"}                      the process exits (open spans are closed first, ok null)
  a:   attributes (numbers that were already computed by the code: nothing is recomputed, no extra IK solve, no servo read)
  agg: hot calls counted inside the span instead of spans of their own: {name: [calls, seconds]} (IK solves, clearance checks,
       camera frames, the corner / piece nets, twin simulation ticks ...); "ik solve" also carries [.., converged, sum of the
       converged residuals in mm, IK residual evaluations]; "goal clamped" (LeRobot's max_relative_target warnings, a stream's)
       [.., 0, sum of the largest clamp per warning in deg, joints clamped]
  log: the program's own printed lines while the span was the innermost one ([seconds into the span, text], at most 60)

Kinds: think (Stockfish), wait (a person, the board-state service), plan (the twin: IK, clearance, search, TOPP), motion (the arm
streams a plan, the jaw moves, the arm settles), look (wrist frames + nets + board fit), check (grasp check, plan validation,
servo pre-flight), ctl (containers: hop, robot move, pick ...). st: the state of the pipeline diagram the span's own time counts
for (engine, arm, confirm, person, pause; cl_* the wrist closed loop, ol_* the runner's open-loop planner, home).
Overhead: two clock reads and a dict update per wrapped call; a span is two short lines of JSON."""
import atexit
import functools
import itertools
import json
import os
import re
import sys
import threading
import time
from pathlib import Path

TRACE_DIR = Path(os.environ.get("CHESS_TRACE_DIR", "~/Desktop/chess/run_logs/trace")).expanduser()
MAX_LOG = 60
T = None                                  # the Tracer, once installed
IKC = [0, 0, 0.0, 0, 0.0]                 # IK solves: calls, converged, sum of converged residuals (mm), residual evaluations, seconds


def _r(x, n=2):
    try:
        return None if x is None else round(float(x), n)
    except (TypeError, ValueError):
        return None


def _mm(v, n=1):
    try:
        return [round(float(x) * 1000, n) for x in v]
    except TypeError:
        return None


def _norm(v):
    try:
        return float(sum(float(x) ** 2 for x in v) ** 0.5)
    except TypeError:
        return None


class Span:
    __slots__ = ("id", "parent", "name", "kind", "st", "t0", "a", "agg", "log", "ik0", "cnt", "cnt0", "line", "priv")

    def __init__(self, sid, parent, name, kind, st, t0, a):
        self.id, self.parent, self.name, self.kind, self.st, self.t0 = sid, parent, name, kind, st, t0
        self.priv = {k: a.pop(k) for k in [k for k in a if k.startswith("_")]}     # the extractors' own notes: not written
        self.a = a
        self.agg, self.log, self.ik0, self.cnt, self.cnt0, self.line = {}, [], None, None, None, False


def cur_span():
    """The span whose post-extractor is running (the wrapper sets it)."""
    return getattr(T.tl, "cur", None) if T is not None else None


def in_ctx(sp, prefix):
    while sp is not None:
        if sp.st and sp.st.startswith(prefix):
            return True
        sp = sp.parent
    return False


def ancestor(sp, name):
    while sp is not None:
        if sp.name == name:
            return sp
        sp = sp.parent
    return None


class Tracer:
    def __init__(self, path, meta):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.f = open(self.path, "a", buffering=1)
        self.lock = threading.Lock()
        self.ids = itertools.count(1)
        self.tl = threading.local()
        self.main = threading.main_thread()
        self.t_base, self.m_base = time.time(), time.monotonic()
        self.off = False
        self.hop = None                    # the hop in progress: dict(phase, P, letter ...)
        self.last_scale = None              # the speed-cap scale the last retime chose (Session.execute reads it)
        self.last_topp = None
        self.meta = meta
        self.write({"ev": "meta", "t": self.now(), **meta})
        self.root = self.begin("game", "ctl", "run", {"argv": meta.get("argv", [])[1:40]})

    # ---------------------------------------------------------------- plumbing
    def now(self):
        return self.t_base + (time.monotonic() - self.m_base)

    def write(self, rec):
        if self.off:
            return
        try:
            line = json.dumps(rec, separators=(",", ":"), default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x))
            with self.lock:
                self.f.write(line + "\n")
        except Exception as e:  # noqa: BLE001  (tracing never stops the game)
            self.off = True
            try:
                sys.__stderr__.write(f"trace: writing {self.path} failed ({e!r}); tracing off\n")
            except Exception:  # noqa: BLE001
                pass

    def stack(self):
        s = getattr(self.tl, "s", None)
        if s is None:
            s = self.tl.s = []
            if threading.current_thread() is self.main and getattr(self, "root", None) is not None:
                s.append(self.root)
        return s

    def top(self):
        s = self.stack()
        return s[-1] if s else None

    def begin(self, name, kind, st=None, a=None, cnt=None, ik=False, line=False):
        s = self.stack()
        if not line:                       # work begins: a confirm / pause the line parser opened is over
            while s and s[-1].line and s[-1].kind == "wait" and s[-1].st in ("confirm", "pause"):
                self.end(s[-1])
        parent = s[-1] if s else None
        if st is None:
            st = parent.st if parent is not None else "run"
        sp = Span(next(self.ids), parent, name, kind, st, self.now(), a or {})
        sp.line = line
        if ik:
            sp.ik0 = list(IKC)
        if cnt is not None:
            try:
                sp.cnt, sp.cnt0 = cnt, cnt()
            except Exception:  # noqa: BLE001
                sp.cnt = None
        s.append(sp)
        self.write({"ev": "b", "id": sp.id, "p": parent.id if parent else None, "name": name, "kind": kind, "st": st, "t0": round(sp.t0, 3),
                    "a": sp.a})
        return sp

    def end(self, sp, ok=True, a=None, err=None):
        s = self.stack()
        if sp in s:                        # anything still open above it (a line-driven span) ends with it
            while s and s[-1] is not sp:
                self._finish(s.pop(), None, None, None)
            s.pop()
        self._finish(sp, ok, a, err)

    def _finish(self, sp, ok, a, err):
        t1 = self.now()
        if a:
            sp.a.update(a)
        if sp.ik0 is not None:
            d = [IKC[i] - sp.ik0[i] for i in range(5)]
            if d[0]:
                sp.a["ik"] = {"solves": d[0], "converged": d[1], "res_mm": round(d[2] / d[1], 4) if d[1] else None, "res_evals": d[3],
                              "s": round(d[4], 3)}
        if sp.cnt is not None:
            try:
                c1 = sp.cnt()
                sp.a["work"] = {"ik_res": c1[0] - sp.cnt0[0], "clear_calls": c1[1] - sp.cnt0[1],
                                "units": (c1[0] - sp.cnt0[0]) + 20 * (c1[1] - sp.cnt0[1])}
            except Exception:  # noqa: BLE001
                pass
        rec = {"ev": "e", "id": sp.id, "p": sp.parent.id if sp.parent else None, "name": sp.name, "kind": sp.kind, "st": sp.st,
               "t0": round(sp.t0, 3), "t1": round(t1, 3), "dur": round(t1 - sp.t0, 4), "ok": ok, "a": sp.a}
        if sp.agg:
            rec["agg"] = {k: [v[0], round(v[1], 4)] + [round(x, 4) for x in v[2:]] for k, v in sp.agg.items()}
        if sp.log:
            rec["log"] = sp.log
        if err is not None:
            rec["err"] = f"{type(err).__name__}: {err}"[:400]
        self.write(rec)

    def update(self, sp, **a):
        """New attributes of an open span, published at once (the panel shows a live ply's move before it ends)."""
        sp.a.update(a)
        self.write({"ev": "u", "id": sp.id, "a": a})

    def agg(self, name, dt, extra=None):
        sp = self.top()
        if sp is None:
            return
        v = sp.agg.get(name)
        if v is None:
            v = sp.agg[name] = [0, 0.0] + ([0.0] * len(extra) if extra else [])
        v[0] += 1
        v[1] += dt
        if extra:
            for i, x in enumerate(extra):
                v[2 + i] += x

    def close_all(self, why):
        s = self.stack()
        while len(s) > 1:
            self._finish(s.pop(), None, None, None)
        if s:
            self._finish(s.pop(), None, {"exit": why}, None)
        self.write({"ev": "x", "t": round(self.now(), 3), "why": why})
        self.off = True

    # ---------------------------------------------------------------- the game, from the lines play_loop.py prints
    G_YOUR = re.compile(r"^YOUR MOVE \((\w+), move (\d+)\)")
    G_YOURS = re.compile(r"^PLY (\d+) (\S+): yours, seen on the board after (\d+) s")
    G_ENGINE = re.compile(r"^ENGINE plays (\S+) \(([a-h][1-8][a-h][1-8][qrbn]?)\)")
    G_RETRY = re.compile(r"^PLY (\d+) (\S+): try (\d+) stopped \((.*)\)")
    G_PLY = re.compile(r"^PLY (\d+) (\S+): (.*)$")
    G_BY = re.compile(r"^(\S+) in ([\d.]+) s")
    G_CONFIRM = re.compile(r"^\s+confirming (\S+) with the board-state service")
    G_PAUSE = re.compile(r"^PAUSE(?: \(--engine, no keyboard\))?: (.*)$")
    G_END = re.compile(r"^(GAME:|GAME OVER|STOPPED)")

    def find(self, pred):
        for sp in reversed(self.stack()):
            if pred(sp):
                return sp
        return None

    def end_down_to(self, pred):
        """End the innermost span matching pred and everything above it."""
        sp = self.find(pred)
        if sp is not None:
            self.end(sp)

    def robot_ply(self, san=None, uci=None):
        sp = self.find(lambda x: x.name == "ply")
        if sp is not None and sp.a.get("who") == "robot" and not sp.a.get("done"):
            return sp
        if sp is not None:
            self.end(sp)
        self.end_down_to(lambda x: x.line and x.kind == "wait")
        return self.begin("ply", "ctl", "ply", {"who": "robot", "san": san, "uci": uci}, line=True)

    def on_line(self, line):
        if threading.current_thread() is not self.main or self.off:
            return
        txt = line.rstrip()
        if not txt:
            return
        top = self.top()
        if top is not None and len(top.log) < MAX_LOG:
            top.log.append([round(self.now() - top.t0, 2), txt[:240]])
        m = self.G_YOUR.match(txt)
        if m:
            self.end_down_to(lambda x: x.name == "ply")
            self.begin("ply", "ctl", "ply", {"who": "person", "side": m.group(1), "move_no": int(m.group(2))}, line=True)
            self.begin("person's move", "wait", "person", {}, line=True)
            return
        m = self.G_YOURS.match(txt)
        if m:
            sp = self.find(lambda x: x.name == "ply" and x.a.get("who") == "person")
            if sp is not None:
                self.update(sp, ply=int(m.group(1)), san=m.group(2))
                w = self.find(lambda x: x.name == "person's move")
                if w is not None:
                    self.end(w, True, {"seen_after_s": int(m.group(3)), "san": m.group(2)})
                self.end(sp, True)
            return
        m = self.G_ENGINE.match(txt)
        if m:
            ply = self.robot_ply(m.group(1), m.group(2))
            self.update(ply, san=m.group(1), uci=m.group(2))
            self.end_down_to(lambda x: x.name == "arm move")
            self.begin("arm move", "ctl", "arm", {"san": m.group(1), "uci": m.group(2)}, line=True)
            return
        m = self.G_RETRY.match(txt)
        if m:
            sp = self.find(lambda x: x.name == "arm move")
            if sp is not None:
                self.update(sp, tries=int(m.group(3)) + 1, retries=(sp.a.get("retries") or []) + [m.group(4)[:200]])
            return
        m = self.G_PLY.match(txt)
        if m:
            sp = self.find(lambda x: x.name == "arm move")
            rest = m.group(3)
            if sp is not None:
                b = self.G_BY.match(rest)
                ok = not rest.startswith("FAILED")
                self.end(sp, ok, {"ply": int(m.group(1)), "result": rest[:300], "by": b.group(1) if b else ("hand" if not ok else None),
                                  "seconds": float(b.group(2)) if b else None})
                ply = self.find(lambda x: x.name == "ply")
                if ply is not None:
                    self.update(ply, ply=int(m.group(1)), by=b.group(1) if b else ("hand" if not ok else None), ok=ok, done=True)
            return
        m = self.G_CONFIRM.match(txt)
        if m:
            self.begin("board-state confirm", "wait", "confirm", {"san": m.group(1)}, line=True)
            return
        m = self.G_PAUSE.match(txt)
        if m:
            self.end_down_to(lambda x: x.line and x.st in ("confirm", "pause"))
            self.begin("waiting for help", "wait", "pause", {"why": m.group(1)[:240]}, line=True)
            return
        if self.G_END.match(txt):
            s = self.stack()
            while len(s) > 1:
                self.end(s[-1])

    # ---------------------------------------------------------------- the hop's own stage (run_real.hop keeps it in a local)
    def hop_phase(self):
        return (self.hop or {}).get("phase")


class _Tee:
    """sys.stdout that also hands each complete line to the tracer (its innermost span's log, the game's line-driven spans)."""

    def __init__(self, inner, tracer):
        self._inner, self._t, self._buf, self._busy = inner, tracer, "", False

    def write(self, s):
        n = self._inner.write(s)
        if not self._busy and isinstance(s, str):
            self._busy = True
            try:
                self._buf += s
                if "\n" in self._buf:
                    *lines, self._buf = self._buf.split("\n")
                    for ln in lines:
                        self._t.on_line(ln)
                if len(self._buf) > 4000:
                    self._buf = self._buf[-4000:]
            except Exception:  # noqa: BLE001
                pass
            finally:
                self._busy = False
        return n

    def flush(self):
        return self._inner.flush()

    def __getattr__(self, k):
        return getattr(self._inner, k)


# ==================================================================== wrapping
WRAPPED, MISSING = [], []


def _resolve(spec):
    mod, path = spec
    m = sys.modules.get(mod)
    if m is None:
        __import__(mod)
        m = sys.modules[mod]
    owner = m
    parts = path.split(".")
    for p in parts[:-1]:
        owner = getattr(owner, p)
    return owner, parts[-1]


def wrap(target, name, kind="ctl", st=None, pre=None, post=None, on_begin=None, on_end=None, cnt=None, ik=False, agg=False, okf=None):
    """Wrap target = (module name, "Class.method" or "function") in a span (or, agg=True, a counter in the innermost span).
    name / st may be callables (args, kwargs, parent) -> value. Never raises: a failure is listed in MISSING."""
    label = f"{target[0]}:{target[1]}"
    try:
        owner, attr = _resolve(target)
        raw = owner.__dict__.get(attr) if isinstance(owner, type) else None
        if isinstance(raw, (staticmethod, classmethod)):
            MISSING.append(f"{label} (static/class method: not wrapped)")
            return
        orig = getattr(owner, attr)
        if getattr(orig, "_traced", False):
            return
        if not callable(orig):
            raise TypeError("not callable")
    except Exception as e:  # noqa: BLE001
        MISSING.append(f"{label} ({type(e).__name__}: {e})"[:200])
        return

    if agg:
        @functools.wraps(orig)
        def w(*args, **kw):
            t = T
            if t is None or t.off:
                return orig(*args, **kw)
            t0 = time.perf_counter()
            try:
                return orig(*args, **kw)
            finally:
                try:
                    t.agg(name, time.perf_counter() - t0)
                except Exception:  # noqa: BLE001
                    pass
    else:
        fallback = name if isinstance(name, str) else target[1]

        @functools.wraps(orig)
        def w(*args, **kw):
            t = T
            if t is None or t.off:
                return orig(*args, **kw)
            errs = []
            try:
                parent = t.top()
            except Exception:  # noqa: BLE001
                return orig(*args, **kw)
            try:
                nm = name(args, kw, parent) if callable(name) else name
            except Exception as e:  # noqa: BLE001
                nm = fallback
                errs.append(e)
            try:
                s_ = st(args, kw, parent) if callable(st) else st
            except Exception as e:  # noqa: BLE001
                s_ = None
                errs.append(e)
            try:
                a = dict(pre(*args, **kw) or {}) if pre else {}
            except Exception as e:  # noqa: BLE001
                a = {}
                errs.append(e)
            try:
                c = cnt(args) if cnt else None
            except Exception:  # noqa: BLE001
                c = None
            try:
                if on_begin:
                    on_begin(t, args, kw)
            except Exception as e:  # noqa: BLE001
                errs.append(e)
            if errs:
                a["trace_err"] = repr(errs[0])[:160]
            try:
                sp = t.begin(nm, kind, s_, a, c, ik)
            except Exception:  # noqa: BLE001
                return orig(*args, **kw)
            try:
                r = orig(*args, **kw)
            except BaseException as e:
                try:
                    t.tl.cur = sp
                    if on_end:
                        on_end(t, None, args, kw, e)
                except Exception:  # noqa: BLE001
                    pass
                try:
                    t.end(sp, False, None, e)
                except Exception:  # noqa: BLE001
                    pass
                raise
            a2, ok = None, True
            try:
                t.tl.cur = sp
                a2 = post(r, *args, **kw) if post else None
                ok = okf(r) if okf else True
            except Exception as e:  # noqa: BLE001
                a2 = {"trace_err": repr(e)[:160]}
            try:
                if on_end:
                    on_end(t, r, args, kw, None)
            except Exception:  # noqa: BLE001
                pass
            try:
                t.end(sp, ok, a2)
            except Exception:  # noqa: BLE001
                pass
            return r
    w._traced = True
    try:
        setattr(owner, attr, w)
        WRAPPED.append(label)
    except Exception as e:  # noqa: BLE001
        MISSING.append(f"{label} (setattr: {e})")


# -------------------------------------------------------------------- attribute extractors (numbers the code already has)
def plan_attrs(p):
    try:
        a = {"plan": p.name, "ok": bool(p.ok), "ticks": len(p.traj), "planned_s": _r(p.duration_s), "plan_s": _r(p.plan_s),
             "checkpoints": len(p.checkpoints or [])}
        if not p.ok:
            a["why"] = str(p.why)[:300]
        c = getattr(p, "clearance", None) or {}
        if c.get("min_mm") is not None and c["min_mm"] == c["min_mm"]:
            a["clear_min_mm"] = _r(c["min_mm"])
            a["clear_kind"] = c.get("kind")
            a["clear_by_kind"] = {k: _r(v, 1) for k, v in (c.get("by_kind") or {}).items()}
        if c.get("alternatives"):
            a["search"] = [{"kind": x.get("kind"), "piece": x.get("piece"), "chosen": x.get("chosen"), "nb_mm": x.get("nb_mm"),
                            "from_mm": (x.get("tried") or [{}])[0].get("nb_mm"), "evals": x.get("evals"), "s": x.get("search_s"),
                            "tried": [[t.get("name"), t.get("nb_mm"), t.get("evals")] for t in (x.get("tried") or [])[1:]]} for x in c["alternatives"]]
        if c.get("verified"):
            v = c["verified"]
            a["not_worse"] = {"kept": v.get("kept"), "why": v.get("why"), "searched_mm": _r(v.get("searched_mm")), "plain_mm": _r(v.get("plain_mm"))}
        if c.get("placement_tries"):
            a["placement_tries"] = [{"yaw_deg": t.get("yaw_deg"), "err_mm": t.get("err_mm"), "ok": t.get("ok")} for t in c["placement_tries"]
                                    if isinstance(t, dict)][:8]
        res = getattr(p, "result", None)
        if res is not None and getattr(res, "err_mm", None) is not None:
            a["twin_place_err_mm"] = _r(res.err_mm)
        cm = getattr(p, "clear_m", None)
        if cm is not None and len(cm):
            import numpy as np
            v = np.asarray(cm, float)
            if np.isfinite(v).any():
                a["planned_clear_min_mm"] = _r(np.nanmin(v) * 1000, 1)
        return a
    except Exception as e:  # noqa: BLE001
        return {"trace_err": repr(e)[:160]}


def twin_cnt(args):
    tw = args[0]
    return lambda: (tw.kin.n_res, tw.mo.cl.n_calls)


def motion_cnt(args):
    mo = args[0]
    return lambda: (mo.kin.n_res, mo.cl.n_calls)


def mv_attr(args, i=2):
    try:
        mv = args[i]
        return {"uci": mv.uci()}
    except Exception:  # noqa: BLE001
        return {}


# -------------------------------------------------------------------- the replayer: per-tick numbers it already has
def _hook_for(rp):
    h = getattr(rp, "_trace_hook", None)
    if h is not None:
        return h
    import numpy as np
    st = {"on": False}

    def hook(kind, data):
        if not st["on"]:
            return
        try:
            if kind == "tick":
                i, q, qm, ph, _ = data
                e = np.abs(np.asarray(qm, float)[:6] - np.asarray(q, float)[:6])
                np.maximum(st["emax"], e, out=st["emax"])
                st["n"] += 1
                t = time.monotonic()
                if ph != st["ph"]:
                    if st["ph"] is not None:
                        st["phases"][st["ph"]] = st["phases"].get(st["ph"], 0.0) + t - st["tph"]
                    st["ph"], st["tph"] = ph, t
                dv = float(getattr(rp, "last_dev_mm", 0.0) or 0.0)
                if dv > st["dev"]:
                    st["dev"] = dv
            elif kind == "abort":
                st["abort"] = str(data)[:300]
            elif kind == "drift_warn":
                st["drift"] += 1
        except Exception:  # noqa: BLE001
            pass

    def reset():
        st.update(on=True, n=0, emax=np.zeros(6), ph=None, tph=time.monotonic(), phases={}, dev=0.0, abort=None, drift=0)

    hook.st, hook.reset = st, reset
    rp._trace_hook = hook
    try:
        rp.hooks.append(hook)
    except Exception:  # noqa: BLE001
        pass
    return hook


def stream_pre(rp, plan):
    h = _hook_for(rp)
    h.reset()
    n = len(plan.traj)
    sc = float(getattr(rp, "scale", 1.0) or 1.0)
    rp._trace_snap = (rp.commanded, getattr(rp, "paced_s", 0.0), len(getattr(rp, "trim_log", []) or []), getattr(rp, "max_hp_mm", 0.0))
    return {"plan": plan.name, "ticks": n, "planned_s": _r(n * plan.dt), "scale": _r(sc, 3), "expected_s": _r(n * plan.dt / max(sc, 1e-3)),
            "ckpts": [[int(c[0]), _r(__import__("math").degrees(float(c[1])), 1) if c[1] is not None else None, str(c[2])] for c in (plan.checkpoints or [])][:6]}


def stream_post(r, rp, plan):
    import numpy as np
    h = _hook_for(rp)
    st = h.st
    st["on"] = False
    if st.get("ph") is not None:
        st["phases"][st["ph"]] = st["phases"].get(st["ph"], 0.0) + time.monotonic() - st["tph"]
    c0, p0, tl0, hp0 = getattr(rp, "_trace_snap", (0, 0.0, 0, 0.0))
    emax = np.degrees(st["emax"])
    a = {"ticks_sent": rp.commanded - c0, "paced_s": _r(getattr(rp, "paced_s", 0.0) - p0), "track_max_deg": [round(float(x), 2) for x in emax[:5]],
         "jaw_track_max_deg": _r(emax[5], 2), "track_worst_joint": int(np.argmax(emax[:5])), "dev_max_mm": _r(st["dev"], 1),
         "phases_s": {k: round(v, 2) for k, v in st["phases"].items()}, "trims": len(getattr(rp, "trim_log", []) or []) - tl0}
    if getattr(rp, "max_hp_mm", 0.0) > hp0:
        a["stall_hp_max_mm"] = _r(rp.max_hp_mm, 1)
    if st.get("drift"):
        a["drift_warnings"] = st["drift"]
    if r:
        hold = {int(c[0]): c[1] for c in (plan.checkpoints or [])}
        a["grasp_checks"] = [{"label": str(x[0]), "ok": bool(x[1]), "jaw_deg": _r(np.degrees(float(x[2])), 1)} for x in r][:6]
        if hold:
            for gc, (_, hd) in zip(a["grasp_checks"], sorted(hold.items())):
                gc["planned_deg"] = _r(np.degrees(float(hd)), 1) if hd is not None else None
    return a


def stream_end(t, r, args, kw, e):
    try:
        if e is not None:
            h = _hook_for(args[0])
            h.st["on"] = False
            if h.st.get("abort"):
                sp = cur_span()
                if sp is not None:
                    sp.a["abort"] = h.st["abort"]
    except Exception:  # noqa: BLE001
        pass


# -------------------------------------------------------------------- state classifiers
def st_go_ready(args, kw, parent):
    if in_ctx(parent, "cl"):
        return "cl_leave"
    if in_ctx(parent, "ol"):
        return "ol_leave"
    return None


def st_snap_home(args, kw, parent):
    if in_ctx(parent, "ol"):
        return "ol_home"
    if in_ctx(parent, "cl"):
        return None
    return "home"


def st_hover(args, kw, parent):
    if T is not None and T.hop is not None and parent is not None and parent.name == "hop":
        return "cl_hover" if T.hop["phase"] in ("start", "hover") else "cl_carry"
    return None


def st_execute(args, kw, parent):
    try:
        nm = str(args[1].name)
    except Exception:  # noqa: BLE001
        return None
    if parent is not None and parent.name == "robot move" and (nm.startswith("move") or nm.startswith("table") or nm.startswith("re-centre")
                                                                 or "->" in nm):
        return "ol_exec"
    return None


def st_plan_move(args, kw, parent):
    return "ol_plan" if in_ctx(parent, "ol") else None


def st_topp(args, kw, parent):
    return "ol_plan" if (parent is not None and parent.st == "ol_exec") else None


def st_servo(args, kw, parent):
    tag = str(kw.get("tag", args[3] if len(args) > 3 else ""))
    if T is not None and T.hop is not None and re.match(r"^(hover|nadir|phover)", tag):
        return "cl_servo"
    return None


def st_look(args, kw, parent):
    if parent is not None and parent.st == "cl_post":
        return None
    if in_ctx(parent, "cl"):
        return "cl_look"
    return "look"


def name_servo(args, kw, parent):
    tag = kw.get("tag", args[3] if len(args) > 3 else "")
    return f"servo {tag}".strip()


def name_look(args, kw, parent):
    return f"look {kw.get('tag', args[1] if len(args) > 1 else '')}".strip()


# hop phases: start -> pick -> closing -> lift -> (check) carry | retry -> place -> release -> post
def jaw_name_st(args, kw, parent):
    h = (T.hop if T is not None else None) or {}
    ph = h.get("phase")
    try:
        deg = float(kw.get("deg", args[1]))
    except Exception:  # noqa: BLE001
        deg = None
    secs = kw.get("seconds", args[2] if len(args) > 2 else 1.0)
    P = h.get("P") or {}
    if ph in ("start", "hover"):
        return "jaw open", "cl_hover"
    if ph == "closing":
        if h.get("closed"):
            return "jaw ease", "cl_close"
        return "jaw close", "cl_close"
    if ph == "retry":
        return "jaw open (retry)", "cl_check"
    if ph in ("release", "place"):
        return "jaw release", "cl_release"
    if ph == "lift" and deg is not None and P and abs(deg - float(P.get("open_deg", 99))) < 0.01:
        return "jaw open (retry)", "cl_check"
    if secs == 0.3:
        return "jaw ease", "cl_close"
    return "jaw", None


def jaw_on_begin(t, args, kw):
    h = t.hop
    if h is None:
        return
    if h["phase"] == "start":
        h["phase"] = "hover"


def jaw_on_end(t, r, args, kw, e):
    h = t.hop
    if h is None:
        return
    if h["phase"] == "closing":
        h["closed"] = True
    if h["phase"] == "place":
        h["phase"] = "released"


def jaw_post(r, *args, **kw):
    if not r:
        return {"deg_cmd": _r(kw.get("deg", args[1] if len(args) > 1 else None), 1), "dry": True}
    import numpy as np
    a = {"deg_cmd": _r(r.get("deg_cmd"), 2), "deg_read": _r(r.get("deg_read"), 2)}
    if a["deg_cmd"] is not None and a["deg_read"] is not None:
        a["read_minus_cmd_deg"] = round(a["deg_read"] - a["deg_cmd"], 2)
    if r.get("arm_moved_deg") is not None:
        a["arm_moved_max_deg"] = _r(np.abs(np.asarray(r["arm_moved_deg"], float)).max(), 2)
    if r.get("goal_minus_meas_deg") is not None:
        a["goal_minus_meas_max_deg"] = _r(np.abs(np.asarray(r["goal_minus_meas_deg"], float)).max(), 2)
    return a


def move_name_st(args, kw, parent):
    h = (T.hop if T is not None else None) or {}
    if parent is not None and parent.name == "hop":
        if h.get("phase") in ("closing", "lift"):
            h["phase"] = "lift"
            return "lift", "cl_lift"
        if h.get("phase") == "retry":
            return "step (retry)", "cl_check"
    return "step", None


def move_pre(w, xy, z):
    import numpy as np
    a = {"to_mm": _mm(list(np.asarray(xy, float)[:2]) + [float(z)])}
    lc = getattr(w, "last_cmd", None)
    if lc is not None:
        d = np.asarray(xy, float)[:2] - np.asarray(lc, float)[:2]
        a["step_mm"] = _r(np.hypot(*d) * 1000, 2)
        a["dz_mm"] = _r((float(z) - float(lc[2])) * 1000, 2)
    return a


def move_post(r, w, *args, **kw):
    ls = getattr(w, "last_settle", None)
    return {"settle_s": ls[0], "settle_drift_mm": ls[1]} if ls else {}


def lift_clear_st(args, kw, parent):
    h = (T.hop if T is not None else None) or {}
    if h.get("phase") in ("carry",):
        return "cl_carry"
    if h.get("phase") in ("release", "released", "post"):
        return "cl_post"
    return "cl_lift" if in_ctx(parent, "cl") else None


def set_down_st(args, kw, parent):
    h = (T.hop if T is not None else None) or {}
    if h.get("phase") == "carry":
        h["phase"] = "place"
        return "cl_place"
    if h.get("phase") in ("released", "release"):
        return "cl_release"
    return None


def hop_pre(a, R, board, square, to=None, **kw):
    out = {"square": square, "to": to or "table", "from_here": bool(kw.get("from_here")), "live": bool(kw.get("live"))}
    try:
        import chess
        out["piece"] = board.piece_at(chess.parse_square(square)).symbol()
    except Exception:  # noqa: BLE001
        pass
    P = kw.get("P") or {}
    out["P"] = {"z_g_mm": _r(P.get("z_g", 0) * 1000, 1), "h_mm": _r(P.get("h", 0) * 1000, 1), "close_deg": P.get("close_deg"), "open_deg": P.get("open_deg")}
    if kw.get("prior") is not None:
        out["prior_mm"] = _mm(kw["prior"])
    if kw.get("place_shift") is not None:
        out["place_shift_mm"] = _mm(kw["place_shift"])
    if kw.get("log_name"):
        out["log_name"] = kw["log_name"]
    return out


def hop_on_begin(t, args, kw):
    t.hop = {"phase": "start", "P": kw.get("P") or {}, "closed": False}


def hop_on_end(t, r, args, kw, e):
    t.hop = None


def hop_post(r, *args, **kw):
    if not isinstance(r, dict):
        return {}
    a = {"ok": bool(r.get("ok")), "stage": r.get("stage"), "why": str(r.get("why"))[:300] if r.get("why") else None, "jaw_deg": r.get("jaw_deg"),
         "piece_xy_mm": _mm(r["piece_xy"]) if r.get("piece_xy") is not None else None, "release": r.get("release"),
         "grasp_checks": r.get("grasp_checks")}
    post = r.get("post") or {}
    if post.get("seen_err_mm") is not None:
        a["seen_err_mm"] = post["seen_err_mm"]
        a["seen_err_norm_mm"] = _r(_norm(post["seen_err_mm"]))
        a["e_g_mm"] = post.get("e_g_mm")
        a["post_reads"] = post.get("n")
    if r.get("error") is not None:
        a["error"] = str(r["error"])[:200]
    return a


def pick_on_begin(t, args, kw):
    if t.hop is not None:
        t.hop["phase"] = "pick"
        t.hop["closed"] = False


def pick_on_end(t, r, args, kw, e):
    if t.hop is not None and e is None:
        t.hop["phase"] = "closing"


def pick_pre(ctrl, prior_xy, letter, h_est, z_g, *a, **kw):
    return {"prior_mm": _mm(prior_xy), "letter": letter, "h_mm": _r(h_est * 1000, 1), "z_g_mm": _r(z_g * 1000, 1)}


def pick_post(r, *args, **kw):
    if not isinstance(r, dict):
        return {}
    a = {"piece_est_mm": _mm(r.get("piece_est")) if r.get("piece_est") is not None else None, "v_est_mm": _r((r.get("v_est") or 0) * 1000),
         "z_hover_mm": _r((r.get("z_hover") or 0) * 1000, 1)}
    try:
        a["prior_to_est_mm"] = _r(_norm([x - y for x, y in zip(r["piece_est"], args[1])]) * 1000)
    except Exception:  # noqa: BLE001
        pass
    return a


def gcheck_on_end(t, r, args, kw, e):
    if t.hop is not None and e is None and isinstance(r, tuple):
        t.hop["phase"] = "carry" if r[0] else "retry"


def gcheck_post(r, *args, **kw):
    held, why = r
    m = re.search(r"stopped (?:only )?(-?[\d.]+) deg above", str(why))
    return {"held": bool(held), "why": str(why)[:200], "gap_deg": float(m.group(1)) if m else None,
            "need_deg": _r(getattr(args[0], "held_deg", None), 2)}


def place_on_begin(t, args, kw):
    if t.hop is not None:
        t.hop["phase"] = "place"


def place_on_end(t, r, args, kw, e):
    if t.hop is not None and e is None:
        t.hop["phase"] = "release"


def post_look_on_begin(t, args, kw):
    if t.hop is not None:
        t.hop["phase"] = "post"


def post_look_post(r, *args, **kw):
    if not isinstance(r, dict):
        return {"seen": False}
    return {"seen_err_mm": r.get("seen_err_mm"), "seen_err_norm_mm": _r(_norm(r.get("seen_err_mm") or [])), "e_g_mm": r.get("e_g_mm"),
            "reads": r.get("n")}


def look_pre(ctrl, tag, piece=False, read=False):
    a = {"tag": tag, "piece": bool(piece), "read": bool(read), "_n": len(ctrl.log)}
    try:
        a["_est"] = [float(x) for x in ctrl.piece_est[:2]]
    except Exception:  # noqa: BLE001
        pass
    return a


def look_post(r, ctrl, tag, *args, **kw):
    import numpy as np
    sp = cur_span()
    n0 = sp.priv.get("_n") if sp is not None else None
    est = sp.priv.get("_est") if sp is not None else None
    rec = ctrl.log[-1] if ctrl.log and (n0 is None or len(ctrl.log) > n0) else {}
    a = {"board": rec.get("board"), "mode": rec.get("mode"), "corners": rec.get("n"), "rms_px": rec.get("rms_px"), "frames": rec.get("frames"),
         "frames_ok": rec.get("frames_ok"), "spread_mm": rec.get("spread_mm"), "trusted": rec.get("trusted")}
    if rec.get("why"):
        a["why"] = str(rec["why"])[:200]
    for k in ("pred_err_mm", "pred_err_deg", "seed_tried", "read_outlier_mm", "settle_s", "piece_cls"):
        if rec.get(k) is not None:
            a[k] = rec[k]
    try:
        if rec.get("T_cam_meas") is not None and rec.get("T_cam_pred") is not None:
            d = (np.asarray(rec["T_cam_meas"], float)[:3, 3] - np.asarray(rec["T_cam_pred"], float)[:3, 3]) * 1000
            a["cam_vs_pred_mm"] = _r(np.linalg.norm(d))
            a["cam_vs_pred_xyz_mm"] = [round(float(x), 1) for x in d]
    except Exception:  # noqa: BLE001
        pass
    T_tcp = r[0] if isinstance(r, tuple) else None
    try:
        if T_tcp is not None:
            p = np.asarray(T_tcp, float)[:3, 3] * 1000
            if rec.get("grasp_point_fk_mm") is not None:
                d = p - np.asarray(rec["grasp_point_fk_mm"], float)
                a["tcp_cam_vs_fk_mm"] = _r(np.hypot(d[0], d[1]))
                a["tcp_cam_vs_fk_dz_mm"] = _r(d[2])
            if rec.get("cmd_mm") is not None:
                d = p - np.asarray(rec["cmd_mm"], float)
                a["tcp_vs_cmd_mm"] = _r(np.hypot(d[0], d[1]))
                a["tcp_vs_cmd_dz_mm"] = _r(d[2])
    except Exception:  # noqa: BLE001
        pass
    if rec.get("piece_xy_meas") is not None:
        a["piece_mm"] = _mm(rec["piece_xy_meas"])
        if est is not None:
            a["piece_vs_est_mm"] = _r(_norm([x - y for x, y in zip(rec["piece_xy_meas"], est)]) * 1000)
    if rec.get("piece_xy_frames_mm"):
        fr = np.asarray(rec["piece_xy_frames_mm"], float)
        a["piece_frames"] = len(fr)
        a["piece_frame_spread_mm"] = _r(np.max(np.linalg.norm(fr - fr.mean(0), axis=1)) * 2) if len(fr) > 1 else 0.0
    return {k: v for k, v in a.items() if v is not None}


def robot_move_pre(s, board, mv, offsets=None, from_here=False, verify=True, scan_offsets=None):
    return {"uci": mv.uci(), "from_here": bool(from_here), "verify": bool(verify), "offsets": len(offsets or {}) + len(scan_offsets or {})}


def robot_move_post(r, *args, **kw):
    return {"verified": getattr(r, "verified", None), "note": str(getattr(r, "note", ""))[:200], "executed": getattr(r, "executed", None)}


def execute_pre(s, plan, floor=None, lock=None):
    a = plan_attrs(plan)
    if floor is not None:
        a["floor_mm"] = _r(floor * 1000, 1)
    if T is not None:
        T.last_scale, T.last_topp = None, None
    return a


def execute_post(r, *args, **kw):
    a = {}
    if T is not None and T.last_scale is not None:
        a["speed_cap_scale"] = T.last_scale
    if T is not None and T.last_topp is not None:
        a["topp"] = T.last_topp
    return a


def retime_post(r, *args, **kw):
    sc = _r(r[1], 3)
    if T is not None:
        T.last_scale = sc
    try:
        a = {"scale": sc, "max_speed": _r(args[1].max_speed, 2)}
        a["stretch_s"] = _r(len(r[0].traj) * r[0].dt / max(r[1], 1e-3) - len(r[0].traj) * r[0].dt)
        return a
    except Exception:  # noqa: BLE001
        return {"scale": sc}


def timed_post(r, *args, **kw):
    try:
        rep = r[1]
        a = {"T_old_s": _r(sum(x.get("T_old", 0) for x in rep if isinstance(x, dict))), "T_new_s": _r(sum(x.get("T_new", 0) for x in rep if isinstance(x, dict))),
             "segments": len(rep)}
        if T is not None:
            T.last_topp = [a["T_old_s"], a["T_new_s"]]
        return a
    except Exception:  # noqa: BLE001
        return {}


def attempt_pre(tw, board, mv, q_start, offsets=None, clock=True):
    a = {"uci": mv.uci()}
    try:
        a["clear_search"] = bool(tw.mo.clear_search)
        a["yaw_offset_deg"] = _r(__import__("math").degrees(tw.mo.yaw_offset), 0)
        if getattr(tw.mo, "avoid_place_yaws", None):
            a["avoid_place_yaws"] = str(tw.mo.avoid_place_yaws)[:80]
    except Exception:  # noqa: BLE001
        pass
    return a


def plan_post(r, *args, **kw):
    return plan_attrs(r)


def cnw_post(r, searched, plain, *a, **kw):
    v = (getattr(r, "clearance", None) or {}).get("verified") or {}
    return {"kept": v.get("kept"), "why": v.get("why"), "searched_mm": _r(v.get("searched_mm")), "plain_mm": _r(v.get("plain_mm"))}


def measure_post(r, *args, **kw):
    try:
        return {"non_min_mm": _r(r[0].get("non_min_mm")), "by_phase": {k: _r(v, 1) for k, v in (r[0].get("non_by_phase") or {}).items()}}
    except Exception:  # noqa: BLE001
        return {}


def clear_search_pre(mo, kind, name, plan, fn):
    return {"what": kind, "piece": name, "_alts": len(mo.clear_alts), "has_plan": plan is not None}


def clear_search_post(r, mo, *args, **kw):
    sp = cur_span()
    n0 = sp.priv.get("_alts") if sp is not None else None
    if n0 is None or len(mo.clear_alts) <= n0:
        return {"searched": False}
    x = mo.clear_alts[-1]
    return {"searched": True, "chosen": x.get("chosen"), "from_mm": (x.get("tried") or [{}])[0].get("nb_mm"), "to_mm": x.get("nb_mm"),
            "evals": x.get("evals"), "budget": __import__("ik_chess.motion", fromlist=["x"]).CLEAR_SEARCH_MAX_EVALS,
            "tried": [[t.get("name"), t.get("nb_mm"), t.get("evals")] for t in (x.get("tried") or [])[1:]]}


def ik_solve_wrap():
    try:
        import ik_chess.arm as A
    except Exception as e:  # noqa: BLE001
        MISSING.append(f"ik_chess.arm:Kin.solve ({e!r})")
        return
    orig = A.Kin.solve
    if getattr(orig, "_traced", False):
        return

    @functools.wraps(orig)
    def solve(self, *a, **k):
        t = T
        if t is None or t.off:
            return orig(self, *a, **k)
        n0, t0 = self.n_res, time.perf_counter()
        r = orig(self, *a, **k)
        dt = time.perf_counter() - t0
        try:
            dn = self.n_res - n0
            ok = r[1] <= 3.5e-4 and r[2] <= 0.6 and abs(r[3]) <= 0.011
            IKC[0] += 1
            IKC[3] += dn
            IKC[4] += dt
            if ok:
                IKC[1] += 1
                IKC[2] += r[1] * 1000
            t.agg("ik solve", dt, (1.0 if ok else 0.0, r[1] * 1000 if ok else 0.0, float(dn)))
        except Exception:  # noqa: BLE001
            pass
        return r
    solve._traced = True
    A.Kin.solve = solve
    WRAPPED.append("ik_chess.arm:Kin.solve")


class _ClampCount:
    """A pass-through filter on the root logger: LeRobot's 'Relative goal position magnitude had to be clamped' warnings (its
    max_relative_target) are counted into the innermost span (the stream that sent the goal) with the clamp size in degrees.
    It never changes what is logged (a filter, not a handler: the root logger's own output stays as it was)."""
    PAIR = re.compile(r"'original goal_pos': (-?[\d.]+),\s*'safe goal_pos': (-?[\d.]+)")

    def filter(self, rec):
        try:
            t = T
            if t is not None and not t.off and "had to be clamped" in str(rec.msg):
                d = [abs(float(x) - float(y)) for x, y in self.PAIR.findall(rec.getMessage())]
                t.agg("goal clamped", 0.0, (max(d) if d else 0.0, float(len(d))))
        except Exception:  # noqa: BLE001
            pass
        return True


def engine_on_begin(t, args, kw):
    t.robot_ply()


def engine_pre(eng, board, limit, *a, **kw):
    return {"limit_s": getattr(limit, "time", None), "fen": board.fen()}


def engine_post(r, *args, **kw):
    try:
        return {"move": r.move.uci() if r.move else None}
    except Exception:  # noqa: BLE001
        return {}


# ==================================================================== install
def install(argv=None):
    """Wrap everything (each in its own try), start the trace file, tee stdout. -> the Tracer (or None: tracing off)."""
    global T
    if T is not None:
        return T
    argv = list(argv or sys.argv)
    out = None
    for i, x in enumerate(argv):
        if x == "--out" and i + 1 < len(argv):
            out = argv[i + 1]
        elif x.startswith("--out="):
            out = x.split("=", 1)[1]
    name = re.sub(r"[^\w.-]+", "_", os.path.basename(os.path.normpath(out)) if out else "run")
    path = TRACE_DIR / f"{time.strftime('%Y%m%d_%H%M%S')}_{name}.jsonl"
    # the modules the game imports anyway, in the order it imports them (play_loop: run_real first, then the runner's cli)
    for mod in ("run_real", "real.cli", "real.session", "real.twin", "real.replay", "real.safety", "real.clr_measure", "ik_chess.motion",
                "ik_chess.arm", "ik_chess.player", "controller", "real_world", "perceive", "chess.engine"):
        try:
            __import__(mod)
        except Exception as e:  # noqa: BLE001
            MISSING.append(f"import {mod} ({type(e).__name__}: {e})"[:200])
    G = "real.session"
    W = [
        # ---- the game
        (("chess.engine", "SimpleEngine.play"), dict(name="engine think", kind="think", st="engine", pre=engine_pre, post=engine_post, on_begin=engine_on_begin)),
        # ---- the wrist closed loop (Yuan's run_real.hop and what it calls)
        (("run_real", "hop"), dict(name="hop", kind="ctl", st="cl", pre=hop_pre, post=hop_post, on_begin=hop_on_begin, on_end=hop_on_end)),
        (("run_real", "grasp_check"), dict(name="grasp check", kind="check", st="cl_check", post=gcheck_post, on_end=gcheck_on_end)),
        (("run_real", "jaw_holds"), dict(name="jaw holds? (reading)", kind="check",
                                         post=lambda r, *a, **k: {"held": r[0], "why": str(r[1])[:200]} if isinstance(r, tuple) else {})),
        (("run_real", "hover_checked"), dict(name="carry hover (held piece checked)", kind="ctl", st="cl_carry",
                                             pre=lambda R, board, key, xy, z, z_min: {"to": key, "z_mm": _r(z * 1000, 1), "z_min_mm": _r(z_min * 1000, 1)})),
        (("controller", "WristServo.pick"), dict(name="pick", kind="ctl", st="cl_descend", pre=pick_pre, post=pick_post, on_begin=pick_on_begin,
                                                 on_end=pick_on_end)),
        (("controller", "WristServo.descend"), dict(name="descend", kind="ctl", st="cl_descend")),
        (("controller", "WristServo.servo"), dict(name=name_servo, kind="ctl", st=st_servo,
                                                  pre=lambda c, fn, z, tag, tol=None, tries=3, piece=False, move=True: {"z_mm": _r(z * 1000, 1), "tries": tries, "piece": piece, "move": move},
                                                  post=lambda r, *a, **k: {"measured": r is not None})),
        (("controller", "WristServo.look"), dict(name=name_look, kind="look", st=st_look, pre=look_pre, post=look_post)),
        (("controller", "WristServo.nadir_look"), dict(name="nadir look", kind="look", st=st_look)),
        (("controller", "WristServo.inward_look"), dict(name="inward look", kind="look", st=st_look)),
        (("controller", "WristServo.step_in"), dict(name="step in", kind="ctl")),
        (("controller", "WristServo.plan_jaw"), dict(name="plan jaw vs neighbours", kind="plan")),
        (("controller", "WristServo.replan_jaw"), dict(name="re-plan jaw", kind="plan")),
        (("controller", "WristServo.to_alt"), dict(name="to the second grasp height", kind="ctl")),
        (("controller", "WristServo.place"), dict(name="place", kind="ctl", st="cl_place", on_begin=place_on_begin, on_end=place_on_end,
                                                  post=lambda r, *a, **k: {k_: _r(v * 1000, 1) for k_, v in (r or {}).items() if isinstance(v, float)})),
        (("controller", "WristServo.release_back"), dict(name="release back", kind="ctl", st="cl_release")),
        (("controller", "WristServo.post_look"), dict(name="post-release look", kind="look", st="cl_post", post=post_look_post,
                                                      on_begin=post_look_on_begin)),
        (("controller", "WristServo.update_piece"), dict(name="piece fuse", agg=True)),
        (("controller", "WristServo.seeded_pose"), dict(name="seeded pose (droop gains)", agg=True)),
        (("real_world", "RealWorld.jaw_here"), dict(name=lambda a, k, p: jaw_name_st(a, k, p)[0], st=lambda a, k, p: jaw_name_st(a, k, p)[1], kind="motion",
                                                    pre=lambda w, deg, seconds=1.0: {"deg": _r(deg, 2), "seconds": seconds}, post=jaw_post,
                                                    on_begin=jaw_on_begin, on_end=jaw_on_end)),
        (("real_world", "RealWorld.move_tcp"), dict(name=lambda a, k, p: move_name_st(a, k, p)[0], st=lambda a, k, p: move_name_st(a, k, p)[1], kind="ctl",
                                                    pre=move_pre, post=move_post)),
        (("real_world", "RealWorld._jog"), dict(name="jog", kind="ctl", pre=lambda w, p, h: {"to_mm": _mm(p)})),
        (("real_world", "RealWorld.wait_still"), dict(name="settle", kind="motion")),
        (("real_world", "RealWorld.carry"), dict(name="carry", kind="ctl", st="cl_carry", pre=lambda w, xy, z, seg=0.2: {"to_mm": _mm(xy), "z_mm": _r(z * 1000, 1)})),
        (("real_world", "RealWorld.lift_clear"), dict(name="lift clear", kind="ctl", st=lift_clear_st, pre=lambda w, z: {"z_mm": _r(z * 1000, 1)})),
        (("real_world", "RealWorld.set_down"), dict(name="set down", kind="ctl", st=set_down_st, pre=lambda w, z: {"z_mm": _r(z * 1000, 1)})),
        (("real_world", "RealWorld.orient_clear"), dict(name="orient clear (heading vs neighbours)", kind="plan")),
        (("real_world", "RealWorld.orient_place"), dict(name="orient place", kind="ctl", st="cl_place")),
        (("real_world", "RealWorld.reorient"), dict(name="reorient", kind="ctl")),
        (("real_world", "RealWorld.turn_to"), dict(name="turn", kind="ctl")),
        (("real_world", "RealWorld.hold_upright"), dict(name="hold upright", kind="plan")),
        (("real_world", "RealWorld.place_options"), dict(name="place options", agg=True)),
        (("real_world", "RealWorld.release_deg"), dict(name="release opening", agg=True)),
        (("real_world", "RealWorld.frame"), dict(name="frame wait", agg=True)),
        (("real_world", "RealWorld.on_look"), dict(name="look log + annotate", agg=True)),
        (("real_world", "RealWorld.record"), dict(name="looks.jsonl", agg=True)),
        (("perceive", "Perception.board_pose"), dict(name="board pose", agg=True)),
        (("perceive", "Perception.corners"), dict(name="corner net", agg=True)),
        (("perceive", "Perception.keypoints"), dict(name="piece net", agg=True)),
        (("perceive", "Perception.piece"), dict(name="piece net", agg=True)),
        (("perceive", "Perception.detect"), dict(name="piece detect", agg=True)),
        (("run_real", "IdealPerception.board_pose"), dict(name="board pose", agg=True)),
        (("run_real", "IdealPerception.piece"), dict(name="piece net", agg=True)),
        # ---- the runner: the session's verbs
        ((G, "Session.robot_move"), dict(name="robot move", kind="ctl", st="ol", pre=robot_move_pre, post=robot_move_post)),
        ((G, "Session.go_home"), dict(name="go home", kind="ctl", st="home")),
        ((G, "Session.go_ready"), dict(name="leave home", kind="ctl", st=st_go_ready)),
        ((G, "Session.snap_home"), dict(name="go home first", kind="ctl", st=st_snap_home)),
        ((G, "Session.plan_to_rest"), dict(name="plan to rest", kind="plan", post=lambda r, *a, **k: plan_attrs(r) if r is not None else {"needed": False})),
        ((G, "Session.hover_squares"), dict(name="hover", kind="ctl", st=st_hover,
                                            pre=lambda s, board, squares, height=None, empty=False, xy=None, from_here=False: {"squares": list(squares), "height_mm": _r((height or 0) * 1000, 1), "from_here": bool(from_here)})),
        ((G, "Session.execute"), dict(name="execute", kind="ctl", st=st_execute, pre=execute_pre, post=execute_post)),
        ((G, "Session.timed"), dict(name="TOPP retime", kind="plan", st=st_topp, post=timed_post)),
        ((G, "retime"), dict(name="speed cap", kind="plan", post=retime_post)),
        ((G, "preflight"), dict(name="servo pre-flight", kind="check")),
        ((G, "Session.verify"), dict(name="verify (overhead)", kind="look", st="ol_verify", post=lambda r, *a, **k: {"verified": r[0], "note": str(r[1])[:200]})),
        ((G, "Session.wrist_offsets"), dict(name="wrist offsets", kind="look")),
        ((G, "Session.set_jaw_here"), dict(name="jaw (runner)", kind="motion")),
        ((G, "Session.open_jaw_here"), dict(name="jaw open (runner)", kind="motion")),
        ((G, "Session.board_look"), dict(name="board look (runner)", kind="look")),
        ((G, "Session.hover_piece"), dict(name="hover piece (runner)", kind="ctl")),
        ((G, "Session.fast_move"), dict(name="fast move", kind="ctl", st="ol")),
        (("real.replay", "validate_trajectory"), dict(name="validate plan", kind="check", post=lambda r, *a, **k: {"rejected": len(r or [])})),
        (("real.replay", "Replayer._stream"), dict(name="stream", kind="motion", pre=stream_pre, post=stream_post, on_end=stream_end)),
        # ---- the runner's twin planner
        (("real.twin", "Twin.plan_move"), dict(name="plan move", kind="plan", st=st_plan_move, pre=lambda tw, b, mv, *a, **k: mv_attr((tw, b, mv)), post=plan_post, cnt=twin_cnt, ik=True)),
        (("real.twin", "_plan_move_scoped"), dict(name="plan + not-worse check", kind="plan", cnt=twin_cnt, ik=True)),
        (("real.twin", "Twin._plan_move_impl"), dict(name="plan attempt", kind="plan", pre=attempt_pre, post=plan_post, cnt=twin_cnt, ik=True)),
        (("real.twin", "_retry_for_placement"), dict(name="placement retries", kind="plan", post=plan_post, cnt=twin_cnt, ik=True)),
        (("real.twin", "choose_not_worse"), dict(name="not-worse choice", kind="plan", post=cnw_post)),
        (("real.clr_measure", "measure"), dict(name="measure clearance on the stream", kind="plan", post=measure_post)),
        (("real.twin", "Twin.plan_hover"), dict(name="plan hover", kind="plan", post=plan_post, cnt=twin_cnt, ik=True,
                                                pre=lambda tw, b, sq, *a, **k: {"squares": list(sq)})),
        (("real.twin", "Twin.plan_go_home"), dict(name="plan go home", kind="plan", post=plan_post, cnt=twin_cnt, ik=True)),
        (("real.twin", "Twin.plan_leave_home"), dict(name="plan leave home", kind="plan", post=plan_post, cnt=twin_cnt, ik=True)),
        (("real.twin", "Twin.plan_joint_move"), dict(name="plan joint move", kind="plan", post=plan_post, cnt=twin_cnt, ik=True)),
        (("real.twin", "Twin.plan_tcp_jog"), dict(name="plan jog", kind="plan", post=plan_post, cnt=twin_cnt, ik=True)),
        (("real.twin", "Twin.plan_recentre"), dict(name="plan re-centre", kind="plan", post=plan_post, cnt=twin_cnt, ik=True)),
        (("real.twin", "Twin.plan_from_table"), dict(name="plan from table", kind="plan", post=plan_post, cnt=twin_cnt, ik=True)),
        (("real.twin", "Twin.plan_to_table"), dict(name="plan to table", kind="plan", post=plan_post, cnt=twin_cnt, ik=True)),
        (("real.twin", "Twin.plan_adjust_first"), dict(name="plan j'adoube first", kind="plan", cnt=twin_cnt, ik=True)),
        (("ik_chess.player", "Player.play"), dict(name="twin player.play", kind="plan", cnt=lambda a: (lambda: (a[0].mo.kin.n_res, a[0].mo.cl.n_calls)), ik=True)),
        (("ik_chess.motion", "Motion._clear_search"), dict(name="clearance search", kind="plan", pre=clear_search_pre, post=clear_search_post, cnt=motion_cnt, ik=True)),
        (("ik_chess.motion", "Skills.pick"), dict(name="twin grasp search", kind="plan", cnt=motion_cnt, ik=True, pre=lambda mo, n, xy: {"piece": n})),
        (("real.twin", "RecSkills.place"), dict(name="twin put-down search", kind="plan", cnt=motion_cnt, ik=True)),
        (("ik_chess.motion", "Skills.go_home"), dict(name="twin home path", kind="plan", cnt=motion_cnt, ik=True)),
        (("ik_chess.motion", "Skills.leave_home"), dict(name="twin leave path", kind="plan", cnt=motion_cnt, ik=True)),
        (("ik_chess.motion", "Motion.travel"), dict(name="travel search", agg=True)),
        (("ik_chess.motion", "Motion.ik_path"), dict(name="ik path", agg=True)),
        (("ik_chess.motion", "Motion.check"), dict(name="clearance check", agg=True)),
        (("ik_chess.motion", "Motion.plan_descent"), dict(name="descent plan", agg=True)),
        (("ik_chess.motion", "Motion.flush"), dict(name="flush (smooth + sim)", agg=True)),
        (("ik_chess.arm", "Servo.run_mj"), dict(name="twin sim run", agg=True)),
        (("ik_chess.arm", "Servo.tick"), dict(name="twin sim tick", agg=True)),
    ]
    for target, kw in W:
        wrap(target, **kw)
    ik_solve_wrap()
    mode = "dry" if (len(argv) > 1 and argv[1] == "dry") else "real" if "--execute" in argv else "other"
    meta = {"argv": argv, "pid": os.getpid(), "mode": mode, "out": out, "cwd": os.getcwd(), "wrapped": WRAPPED, "missing": MISSING,
            "trace_version": 1}
    try:
        T = Tracer(path, meta)
    except Exception as e:  # noqa: BLE001
        print(f"trace: could not start ({e!r}): the game runs untraced", flush=True)
        return None
    sys.stdout = _Tee(sys.stdout, T)
    try:
        import logging
        logging.getLogger().addFilter(_ClampCount())
    except Exception as e:  # noqa: BLE001
        MISSING.append(f"logging filter for LeRobot goal clamps ({e!r})")

    def bye():
        try:
            T.close_all("exit")
        except Exception:  # noqa: BLE001
            pass
    atexit.register(bye)
    print(f"trace: {len(WRAPPED)} functions wrapped, {len(MISSING)} not: spans to {path}", flush=True)
    for m in MISSING:
        print(f"trace: not wrapped: {m}", flush=True)
    return T
