#!/usr/bin/env python3
"""The Observe tab's Pipeline view: what a traced game (yuan-closed-loop/src/closed_loop/traced_play_loop.py, trace_spans.py) did at
every stage, from its span file ~/Desktop/chess/run_logs/trace/<time>_<name>.jsonl. observe.py tails the file with TraceView and
publishes TraceView.doc() as observe/trace while someone watches.

Per ply (a person's move, or the arm's: engine think, arm move, board-state confirm) the time is split EXCLUSIVELY by state: every
moment counts once, for the innermost span running then (its `st`, the state of the pipeline diagram, and its `kind`: plan, motion,
look, check, think, wait, ctl). The latest arm moves also get their waterfall (the exclusive segments in time order) and, per state,
the calculations: IK solves and residuals, clearance checks, the clearance search, plan attempts, TOPP, the streams' planned vs
actual time and tracking error, the looks' timings and errors, the jaw's commands and readings, the grasp checks.

  python3 trace_view.py [TRACE.jsonl]        print the document for a trace (default: the newest), no Firestore
"""
import json
import math
import os
import sys
import time
from collections import defaultdict
from pathlib import Path

TRACE_DIR = Path(os.environ.get("CHESS_TRACE_DIR", "~/Desktop/chess/run_logs/trace")).expanduser()
KEEP_PLIES = 14            # plies whose spans stay in memory (older ones keep only their summary)
SEL_PLIES = 3              # arm moves published with waterfall and calculations
MAX_SEGS = 260             # waterfall segments per move

LABEL = {
    "engine": "Engine think", "arm": "Arm move (other)", "confirm": "Board-state confirm", "person": "Person's move", "pause": "Waiting for help",
    "cl": "Loop bookkeeping", "cl_leave": "Leave home", "cl_hover": "Hover", "cl_look": "Look", "cl_servo": "Servo steps",
    "cl_descend": "Descend", "cl_close": "Close / ease", "cl_check": "Grasp check", "cl_lift": "Lift", "cl_carry": "Carry",
    "cl_place": "Place", "cl_release": "Release", "cl_post": "Post-release look", "home": "Go home",
    "ol": "Runner (other)", "ol_home": "Go home first", "ol_leave": "Leave home", "ol_plan": "Plan", "ol_exec": "Execute",
    "ol_check": "Grasp check", "ol_verify": "Verify", "look": "Look (runner)", "ply": "Between stages", "run": "Outside a move",
}


def rnd(x, n=2):
    try:
        x = float(x)
    except (TypeError, ValueError):
        return None
    return round(x, n) if math.isfinite(x) else None


def tries_text(x):
    """The placement retries as 'heading: landing' pairs (a list of dicts, or its Python text in traces before 12-09)."""
    if isinstance(x, list):
        return " · ".join(f"{t.get('yaw_deg')}°: {t.get('err_mm')} mm" for t in x if isinstance(t, dict))
    if isinstance(x, str):
        import re
        p = re.findall(r"'yaw_deg': ([-\d.]+|None), 'err_mm': ([-\d.]+|None)", x)
        return " · ".join(f"{y}°: {e} mm" for y, e in p) if p else x[:200]
    return None


def newest_traces(n=6):
    try:
        fs = sorted(TRACE_DIR.glob("*.jsonl"), key=lambda p: p.stat().st_mtime, reverse=True)
    except OSError:
        return []
    return fs[:n]


def read_meta(path):
    try:
        with open(path) as f:
            d = json.loads(f.readline())
        return d if d.get("ev") == "meta" else None
    except (OSError, ValueError):
        return None


def pick_trace(live_pids=()):
    """The trace of a live robot process if there is one, else the newest."""
    fs = newest_traces()
    for p in fs:
        m = read_meta(p)
        if m and m.get("pid") in live_pids:
            return p
    return fs[0] if fs else None


class TraceView:
    def __init__(self, path):
        self.path, self.pos, self.buf, self.ino = str(path), 0, b"", None
        self.meta, self.exited = None, None
        self.sp = {}                         # id -> span dict
        self.kids = defaultdict(list)
        self.ply_of = {}
        self.plies = []
        self.cache = {}                      # ply id -> finished summary (moves row)
        self.sel_cache = {}                  # ply id -> finished detail
        self.dropped = set()
        self.t_last = None
        self.version = 0                     # bumps when anything new was read

    # ---------------------------------------------------------------- reading
    def feed(self):
        try:
            st = os.stat(self.path)
        except OSError:
            return False
        if self.ino is not None and st.st_ino != self.ino:
            self.__init__(self.path)
            st = os.stat(self.path)
        self.ino = st.st_ino
        if st.st_size <= self.pos:
            return False
        with open(self.path, "rb") as f:
            f.seek(self.pos)
            data = f.read(min(st.st_size - self.pos, 16 << 20))
        self.pos += len(data)
        parts = (self.buf + data).split(b"\n")
        self.buf = parts.pop()
        for ln in parts:
            try:
                self.on(json.loads(ln))
            except (ValueError, TypeError, KeyError):
                continue
        self.version += 1
        self.prune()
        return True

    def on(self, r):
        ev = r.get("ev")
        if ev == "meta":
            self.meta = r
            return
        if ev == "x":
            self.exited = r.get("t")
            return
        if ev == "u":
            s = self.sp.get(r.get("id"))
            if s is not None:
                s["a"].update(r.get("a") or {})
            return
        sid = r.get("id")
        if sid is None:
            return
        s = self.sp.get(sid)
        if s is None:
            p = r.get("p")
            s = self.sp[sid] = {"id": sid, "p": p, "name": r.get("name"), "kind": r.get("kind"), "st": r.get("st"), "t0": r.get("t0"),
                                "t1": None, "a": dict(r.get("a") or {}), "agg": {}, "ok": None}
            self.kids[p].append(sid)
            if s["name"] == "ply":
                self.ply_of[sid] = sid
                self.plies.append(sid)
            else:
                self.ply_of[sid] = self.ply_of.get(p, 0)
        if ev == "e":
            s["t1"] = r.get("t1")
            s["ok"] = r.get("ok")
            s["a"].update(r.get("a") or {})
            s["agg"] = r.get("agg") or {}
            if r.get("err"):
                s["err"] = r["err"]
            if r.get("log"):
                s["log"] = r["log"][-8:]
        t = r.get("t1") or r.get("t0")
        if t:
            self.t_last = max(self.t_last or 0, t)

    def prune(self):
        if len(self.plies) <= KEEP_PLIES + 2:
            return
        drop = set(self.plies[:-KEEP_PLIES]) - self.dropped
        if not drop:
            return
        for pid in drop:
            if pid not in self.cache and pid in self.sp:      # never summarised (it ended while nobody watched): summarise it now
                try:
                    self.cache[pid] = self.move_row(pid, None)
                except Exception:  # noqa: BLE001
                    pass
        for i in [i for i, p in self.ply_of.items() if p in drop and i not in drop]:
            self.sp.pop(i, None)
            self.ply_of.pop(i, None)
            self.kids.pop(i, None)
        for pid in drop:
            self.kids.pop(pid, None)
            if pid in self.sp:
                self.sp[pid]["pruned"] = True
        self.dropped |= drop
        self.sel_cache = {k: v for k, v in self.sel_cache.items() if k not in drop}

    # ---------------------------------------------------------------- live?
    def alive(self):
        if self.exited is not None or not self.meta:
            return False
        pid = self.meta.get("pid")
        return bool(pid) and os.path.exists(f"/proc/{pid}")

    # ---------------------------------------------------------------- exclusive time
    def subtree(self, root):
        out, st = [], [root]
        while st:
            i = st.pop()
            out.append(i)
            st.extend(self.kids.get(i, ()))
        return out

    def end_of(self, s, now):
        return s["t1"] if s["t1"] is not None else now

    def exclusive(self, root, now):
        """-> list of (st, kind, a, b, span id) segments: each moment of the root span once, for its innermost span."""
        segs = []

        def walk(i, lo, hi):
            s = self.sp.get(i)
            if s is None:
                return
            a, b = max(s["t0"] or lo, lo), min(self.end_of(s, now), hi)
            if b <= a:
                return
            kids = sorted((self.sp[k] for k in self.kids.get(i, ()) if k in self.sp), key=lambda x: x["t0"] or 0)
            t = a
            for k in kids:
                ka, kb = max(k["t0"] or a, a), min(self.end_of(k, now), b)
                if kb <= ka:
                    continue
                if ka > t:
                    segs.append((s["st"], s["kind"], t, ka, i))
                walk(k["id"], ka, kb)
                t = max(t, kb)
            if b > t:
                segs.append((s["st"], s["kind"], t, b, i))

        s = self.sp.get(root)
        if s is None:
            return segs
        walk(root, s["t0"], self.end_of(s, now))
        return segs

    # ---------------------------------------------------------------- per ply
    def move_row(self, pid, now):
        now = now or self.t_last or time.time()
        p = self.sp[pid]
        segs = self.exclusive(pid, now)
        by_st, kinds = defaultdict(float), defaultdict(float)
        for st, k, a, b, _ in segs:
            by_st[st] += b - a
            kinds[k] += b - a
        t1 = self.end_of(p, now)
        a = p["a"]
        row = {"id": pid, "who": a.get("who"), "ply": a.get("ply"), "san": a.get("san"), "uci": a.get("uci"), "by": a.get("by"), "ok": a.get("ok"),
               "t0": rnd(p["t0"], 2), "dur": rnd(t1 - p["t0"], 2), "open": p["t1"] is None,
               "st": {k: rnd(v, 2) for k, v in sorted(by_st.items(), key=lambda kv: -kv[1]) if v >= 0.005},
               "kinds": {k: rnd(v, 2) for k, v in kinds.items() if v >= 0.005}}
        row["acc"] = self.accuracy(pid)
        return row

    def accuracy(self, pid):
        """The inaccuracy numbers of one ply (mm / deg), from the spans' own attributes."""
        acc = {}
        looks, streams, jaws, checks, plans, stream_spans = [], [], [], [], [], []
        for i in self.subtree(pid):
            s = self.sp.get(i)
            if s is None:
                continue
            n, a = s["name"] or "", s["a"]
            if n.startswith("look ") and s["kind"] == "look":
                looks.append(a)
            elif n == "stream":
                streams.append(a)
                stream_spans.append(s)
            elif n.startswith("jaw"):
                jaws.append((n, a))
            elif n == "grasp check":
                checks.append(a)
            elif n == "plan move":
                plans.append(a)
            elif n == "hop":
                if a.get("seen_err_norm_mm") is not None:
                    acc.setdefault("landing", []).append({"to": a.get("to"), "mm": a.get("seen_err_norm_mm"), "xy": a.get("seen_err_mm")})
                if a.get("ok") is False:
                    acc.setdefault("hop_stops", []).append({"from": a.get("square"), "stage": a.get("stage"), "why": (a.get("why") or "")[:120]})
        if looks:
            first = next((x for x in looks if x.get("trusted") is False and x.get("cam_vs_pred_mm") is not None), None)
            tracked = [x["cam_vs_pred_mm"] for x in looks if x.get("trusted") and x.get("cam_vs_pred_mm") is not None]
            res = [x["tcp_vs_cmd_mm"] for x in looks if x.get("tcp_vs_cmd_mm") is not None]
            resz = [abs(x["tcp_vs_cmd_dz_mm"]) for x in looks if x.get("tcp_vs_cmd_dz_mm") is not None]
            fk = [x["tcp_cam_vs_fk_mm"] for x in looks if x.get("tcp_cam_vs_fk_mm") is not None]
            pc = [x["piece_vs_est_mm"] for x in looks if x.get("piece_vs_est_mm") is not None]
            acc["looks"] = {"n": len(looks), "no_board": sum(1 for x in looks if x.get("board") is False),
                            "fk_cam_first_mm": first.get("cam_vs_pred_mm") if first else None,
                            "cam_track_med_mm": rnd(sorted(tracked)[len(tracked) // 2]) if tracked else None,
                            "cmd_residual_max_mm": rnd(max(res)) if res else None, "cmd_residual_z_max_mm": rnd(max(resz)) if resz else None,
                            "cam_vs_fk_max_mm": rnd(max(fk)) if fk else None, "piece_shift_max_mm": rnd(max(pc)) if pc else None,
                            "rms_px_max": rnd(max((x.get("rms_px") or 0) for x in looks))}
        if streams:
            tm = [max((x.get("track_max_deg") or [0])[j] if len(x.get("track_max_deg") or []) > j else 0 for x in streams) for j in range(5)]
            acc["tracking"] = {"max_deg": [rnd(v, 2) for v in tm], "dev_max_mm": rnd(max((x.get("dev_max_mm") or 0) for x in streams), 1),
                               "clamps": sum(((s_.get("agg") or {}).get("goal clamped") or [0])[0] for s_ in stream_spans),
                               "paced_s": rnd(sum((x.get("paced_s") or 0) for x in streams), 2),
                               "stall_hp_max_mm": rnd(max((x.get("stall_hp_max_mm") or 0) for x in streams), 1)}
            gc = [g for x in streams for g in (x.get("grasp_checks") or [])]
            if gc:
                acc["runner_grasp"] = [{"ok": g.get("ok"), "jaw": g.get("jaw_deg"), "plan": g.get("planned_deg")} for g in gc][:4]
        if jaws:
            acc["jaw"] = [{"what": n, "cmd": a.get("deg_cmd"), "read": a.get("deg_read"), "d": a.get("read_minus_cmd_deg")} for n, a in jaws
                          if a.get("deg_read") is not None][:8]
        if checks:
            acc["grasp_check"] = [{"held": c.get("held"), "gap": c.get("gap_deg"), "need": c.get("need_deg")} for c in checks][:4]
        for a in plans:
            if a.get("clear_min_mm") is not None:
                acc.setdefault("clearance", []).append({"min_mm": a.get("clear_min_mm"), "where": a.get("clear_kind"),
                                                        "search": [{"what": x.get("kind"), "from": x.get("from_mm"), "to": x.get("nb_mm")} for x in (a.get("search") or [])][:4],
                                                        "twin_place_err_mm": a.get("twin_place_err_mm")})
        return acc

    # ---------------------------------------------------------------- the calculations of one arm move
    def detail(self, pid, now):
        now = now or self.t_last or time.time()
        p = self.sp[pid]
        segs = self.exclusive(pid, now)
        t0 = p["t0"]
        # waterfall: merge neighbours of the same state and kind
        merged = []
        for st, k, a, b, i in segs:
            if merged and merged[-1]["s"] == st and merged[-1]["k"] == k and a - (t0 + merged[-1]["b"]) < 0.03:
                merged[-1]["b"] = rnd(b - t0, 2)
                continue
            merged.append({"s": st, "k": k, "a": rnd(a - t0, 2), "b": rnd(b - t0, 2), "n": self.sp[i]["name"][:40] if i in self.sp else ""})
        if len(merged) > MAX_SEGS:            # coarser: drop the shortest until it fits, the timeline stays honest (gaps show as nothing)
            keep = sorted(range(len(merged)), key=lambda j: -(merged[j]["b"] - merged[j]["a"]))[:MAX_SEGS]
            merged = [merged[j] for j in sorted(keep)]
        total = self.end_of(p, now) - t0
        by_st = defaultdict(lambda: defaultdict(float))
        names = defaultdict(lambda: defaultdict(lambda: [0, 0.0]))
        for st, k, a, b, i in segs:
            by_st[st][k] += b - a
            nm = (self.sp[i]["name"] if i in self.sp else "?") or "?"
            if nm.startswith("look "):
                nm = "look"
            elif nm.startswith("servo "):
                nm = "servo"
            names[st][nm][1] += b - a
        for i in self.subtree(pid):
            s = self.sp.get(i)
            if s is None or s["id"] == pid:
                continue
            nm = s["name"] or "?"
            nm = "look" if nm.startswith("look ") else "servo" if nm.startswith("servo ") else nm
            names[s["st"]][nm][0] += 1
        states = {}
        for st, kd in by_st.items():
            tot = sum(kd.values())
            if tot < 0.005:
                continue
            top = sorted(names[st].items(), key=lambda kv: -kv[1][1])[:8]
            states[st] = {"s": rnd(tot, 2), "share": rnd(100 * tot / total, 1) if total > 0 else None,
                          "kinds": {k: rnd(v, 2) for k, v in kd.items() if v >= 0.005},
                          "top": [{"n": n, "c": c, "s": rnd(v, 2)} for n, (c, v) in top if v >= 0.005 or c]}
        calc = self.calculations(pid, now)
        for st, c in calc.items():
            states.setdefault(st, {"s": 0.0, "share": 0.0, "kinds": {}, "top": []})["calc"] = c
        return {"id": pid, "total": rnd(total, 2), "segs": merged, "states": states}

    def calculations(self, pid, now):
        """Per state: the numbers behind its time (summed over the state's spans of this ply)."""
        C = defaultdict(lambda: {"plans": 0, "plan_s": 0.0, "ik_solves": 0, "ik_conv": 0, "ik_res_sum": 0.0, "ik_evals": 0, "ik_s": 0.0,
                                 "agg": defaultdict(lambda: [0, 0.0])})
        extra = defaultdict(lambda: defaultdict(list))
        for i in sorted(self.subtree(pid), key=lambda i: (self.sp.get(i) or {}).get("t0") or 0):
            s = self.sp.get(i)
            if s is None:
                continue
            st, n, a, kind = s["st"], s["name"] or "", s["a"], s["kind"]
            c = C[st]
            for k, v in (s.get("agg") or {}).items():
                if k == "ik solve":
                    c["ik_solves"] += v[0]
                    c["ik_s"] += v[1]
                    if len(v) >= 5:
                        c["ik_conv"] += int(v[2])
                        c["ik_res_sum"] += v[3]
                        c["ik_evals"] += int(v[4])
                else:
                    k = k.replace(".", "·")          # Firestore map keys: no dots
                    c["agg"][k][0] += v[0]
                    c["agg"][k][1] += v[1]
            dur = (self.end_of(s, now) - s["t0"]) if s["t0"] else 0.0
            if kind == "plan" and n.startswith("plan ") and n not in ("plan attempt",) and a.get("plan"):
                c["plans"] += 1
                c["plan_s"] += dur
            X = extra[st]
            if n == "clearance search" and a.get("searched"):
                X["search"].append({"what": f"{a.get('what')} {a.get('piece')}", "from": a.get("from_mm"), "to": a.get("to_mm"), "chosen": a.get("chosen"),
                                    "evals": a.get("evals"), "budget": a.get("budget"), "s": rnd(dur, 1),
                                    "tried": "; ".join(f"{t[0]} {t[1]}" for t in (a.get("tried") or []) if isinstance(t, list) and t)[:200]})
            elif n == "plan attempt":
                X["attempts"].append({"search": a.get("clear_search"), "s": rnd(dur, 1), "ok": a.get("ok"), "twin_err_mm": a.get("twin_place_err_mm"),
                                      "yaw_off": a.get("yaw_offset_deg"), "clear_mm": a.get("clear_min_mm")})
            elif n == "not-worse choice":
                X["not_worse"].append({"kept": a.get("kept"), "why": a.get("why"), "searched_mm": a.get("searched_mm"), "plain_mm": a.get("plain_mm"), "s": rnd(dur, 1)})
            elif n == "measure clearance on the stream":
                X["measure"].append({"min_mm": a.get("non_min_mm"), "s": rnd(dur, 1)})
            elif n == "placement retries":
                X["placement"].append({"s": rnd(dur, 1), "tries": tries_text(a.get("placement_tries")), "err_mm": a.get("twin_place_err_mm")})
            elif n == "TOPP retime":
                X["topp"].append({"old": a.get("T_old_s"), "new": a.get("T_new_s"), "s": rnd(dur, 2)})
            elif n == "speed cap":
                X["cap"].append({"scale": a.get("scale"), "stretch_s": a.get("stretch_s")})
            elif n == "stream":
                X["streams"].append({"plan": a.get("plan"), "planned": a.get("planned_s"), "expected": a.get("expected_s"), "actual": rnd(dur, 2),
                                     "scale": a.get("scale"), "paced": a.get("paced_s"), "track": a.get("track_max_deg"), "dev": a.get("dev_max_mm"),
                                     "jaw_track": a.get("jaw_track_max_deg"), "abort": a.get("abort"), "ok": s.get("ok"),
                                     "clamps": ((s.get("agg") or {}).get("goal clamped") or [0])[0],
                                     "clamp_deg": rnd(((s.get("agg") or {}).get("goal clamped") or [0, 0, 0])[2] / max(1, ((s.get("agg") or {}).get("goal clamped") or [1])[0]), 2)})
            elif n.startswith("look ") and kind == "look":
                ag = s.get("agg") or {}
                bp, cn = (ag.get("board pose") or [0, 0])[1], (ag.get("corner net") or [0, 0])[1]
                X["looks"].append({"tag": a.get("tag"), "s": rnd(dur, 2), "frames": a.get("frames"), "ok": a.get("frames_ok"),
                                   "frame_s": rnd((ag.get("frame wait") or [0, 0])[1], 2), "corner_s": rnd(cn, 2), "fit_s": rnd(max(0.0, bp - cn), 2),
                                   "piece_s": rnd((ag.get("piece net") or [0, 0])[1], 2), "io_s": rnd((ag.get("look log + annotate") or [0, 0])[1], 2),
                                   "cam_mm": a.get("cam_vs_pred_mm"), "res_mm": a.get("tcp_vs_cmd_mm"), "res_dz": a.get("tcp_vs_cmd_dz_mm"),
                                   "fk_mm": a.get("tcp_cam_vs_fk_mm"), "piece_mm": a.get("piece_vs_est_mm"), "rms": a.get("rms_px"),
                                   "spread": a.get("spread_mm"), "board": a.get("board"), "why": (a.get("why") or "")[:80]})
            elif n.startswith("jaw"):
                X["jaw"].append({"what": n, "cmd": a.get("deg_cmd"), "read": a.get("deg_read"), "d": a.get("read_minus_cmd_deg"), "s": rnd(dur, 2),
                                 "arm_moved": a.get("arm_moved_max_deg")})
            elif n == "grasp check":
                X["checks"].append({"held": a.get("held"), "gap": a.get("gap_deg"), "need": a.get("need_deg"), "why": (a.get("why") or "")[:120]})
            elif n in ("step", "lift", "step (retry)"):
                X["steps"].append({"step": a.get("step_mm"), "dz": a.get("dz_mm"), "s": rnd(dur, 2), "settle": a.get("settle_s")})
            elif n == "engine think":
                X["engine"].append({"limit": a.get("limit_s"), "move": a.get("move"), "s": rnd(dur, 2)})
            elif n == "hop":
                X["hop"].append({"from": a.get("square"), "to": a.get("to"), "ok": a.get("ok"), "stage": a.get("stage"), "why": (a.get("why") or "")[:160],
                                 "land_mm": a.get("seen_err_norm_mm"), "s": rnd(dur, 1)})
            elif n == "post-release look":
                X["post"].append({"err": a.get("seen_err_mm"), "mm": a.get("seen_err_norm_mm"), "reads": a.get("reads")})
            elif n in ("plan move", "plan hover", "plan go home", "plan leave home", "plan jog", "plan joint move") and a.get("clear_min_mm") is not None and n != "plan jog":
                X["clear"].append({"plan": a.get("plan"), "min_mm": a.get("clear_min_mm"), "where": a.get("clear_kind"), "plan_s": a.get("plan_s"),
                                   "wall_s": rnd(dur, 1), "ticks": a.get("ticks"), "planned_s": a.get("planned_s")})
            elif n == "validate plan" and a.get("rejected"):
                X["rejected"].append({"n": a.get("rejected")})
        out = {}
        for st, c in C.items():
            d = {}
            if c["plans"]:
                d["plans"] = c["plans"]
                d["plan_s"] = rnd(c["plan_s"], 2)
            if c["ik_solves"]:
                d["ik"] = {"solves": c["ik_solves"], "conv_pct": rnd(100 * c["ik_conv"] / c["ik_solves"], 1),
                           "res_mm": rnd(c["ik_res_sum"] / c["ik_conv"], 4) if c["ik_conv"] else None, "evals": c["ik_evals"], "s": rnd(c["ik_s"], 2)}
            if c["agg"]:
                d["agg"] = {k: {"n": v[0], "s": rnd(v[1], 3)} for k, v in sorted(c["agg"].items(), key=lambda kv: -kv[1][1])[:10]}
            for k, v in extra[st].items():
                d[k] = v[-16:]
            if d:
                out[st] = d
        return out

    # ---------------------------------------------------------------- the document
    def current(self, now):
        if not self.alive():
            return None
        open_ = [s for s in self.sp.values() if s["t1"] is None and s["name"] != "game"]
        if not open_:
            return {"st": "run", "path": [], "since": None}
        deep = max(open_, key=lambda s: (self.depth(s), s["t0"] or 0))
        path, s = [], deep
        while s is not None and s["name"] != "game":
            path.append(s["name"])
            s = self.sp.get(s["p"])
        return {"st": deep["st"], "name": deep["name"], "kind": deep["kind"], "path": path[::-1][-7:], "since": rnd(deep["t0"], 2),
                "ply": self.ply_of.get(deep["id"])}

    def depth(self, s):
        d = 0
        while s is not None and d < 60:
            s = self.sp.get(s["p"])
            d += 1
        return d

    def doc(self, now=None):
        now = now or time.time()
        live = self.alive()
        tnow = now if live else (self.t_last or now)
        rows = []
        for pid in self.plies[-16:]:
            s = self.sp.get(pid)
            if pid in self.cache:
                rows.append(self.cache[pid])
                continue
            if s is None:
                continue
            r = self.move_row(pid, tnow)
            if s["t1"] is not None:
                self.cache[pid] = r
            rows.append(r)
        robot = [pid for pid in self.plies if (self.sp.get(pid) or {}).get("a", {}).get("who") == "robot" and pid in self.sp and not self.sp[pid].get("pruned")]
        sels = []
        for pid in robot[-SEL_PLIES:][::-1]:
            s = self.sp[pid]
            if pid in self.sel_cache:
                d = self.sel_cache[pid]
            else:
                d = self.detail(pid, tnow)
                if s["t1"] is not None:
                    self.sel_cache[pid] = d
            sels.append(d)
        last = {}
        for r in rows:
            if r.get("who") != "robot" and r.get("who") != "person":
                continue
            for st, v in (r.get("st") or {}).items():
                last[st] = {"s": v, "share": rnd(100 * v / r["dur"], 1) if r.get("dur") else None, "ply": r.get("ply"), "san": r.get("san")}
        m = self.meta or {}
        argv = m.get("argv") or []
        return {"v": 1, "file": Path(self.path).name, "live": live, "mode": m.get("mode"), "pid": m.get("pid"), "out": m.get("out"),
                "started": rnd(m.get("t"), 1), "t_last": rnd(self.t_last, 2), "exited": rnd(self.exited, 1),
                "wrapped": len(m.get("wrapped") or []), "missing": (m.get("missing") or [])[:12],
                "argv": " ".join(str(x) for x in argv[1:])[:400],
                "current": self.current(tnow), "moves": rows, "sel": sels, "last": last, "labels": LABEL}


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else pick_trace()
    if not path:
        sys.exit(f"no trace in {TRACE_DIR}")
    v = TraceView(path)
    v.feed()
    d = v.doc()
    s = json.dumps(d, indent=1, default=str)
    print(s)
    print(f"# {len(s) // 1024} KB, {len(v.sp)} spans, {len(v.plies)} plies", file=sys.stderr)


if __name__ == "__main__":
    main()
