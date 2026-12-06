"""ACT grasp demo collection as a web app (docs/act_teleop/PROTOCOL.md). The page lists the dataset specs
(docs/act_teleop/datasets/*.json, dataset_specs.py), lets you define a new one (pieces, colours, squares, offsets,
neighbours, knight facings, repeats, the keep/reject thresholds) and starts collecting any of them at once, with the arm
already connected. While collecting it shows how to set the board up for each demo, the live cameras and the step the
session is on; voice ("next", "done", "keep", "reject", "cancel", "centre", "end", "halt") or keys drive it.

Per demo:  SETUP (board diagram; setter places the pieces) -next-> 2 s countdown -> IK finds the piece and hovers over
it at full speed, the leader moving with the arm -> HOVERED (operator takes the leader) -next-> hand-over check while
the leader still holds, then it goes limp -> RECORDING (stops by itself once the piece is held, lifted and still, or on
"done") -> REVIEW (automatic keep / reject with the reasons; "keep" / "reject" override) -next-> 2 s countdown -> the
setter holds the piece, the jaw opens, the arm lifts straight up and goes to the ready pose -> next SETUP (the same row
again after a reject).

FREE MODE (the button on the dataset list, or at a row's SETUP): teleop as lelab's, nothing recorded. The leader goes
limp, the page asks to align the two arms (showing every joint's gap), and SPACE starts teleop: the follower goes
straight to wherever the leader is. D ends it and the arm lifts straight up and goes back to the ready pose.

  python src/policy/act_grasp/collect_app.py --leader-port /dev/serial/by-id/<leader> --leader-id New \
      --dataset local/act_grasp_v1 --i-am-at-the-robot          # then open http://localhost:8010
  python src/policy/act_grasp/collect_app.py --ui-only          # the page with a simulated session, no hardware

A spec's rows skip the ones its dataset's meta/episode_labels.csv already has, half of every block first
(schedule.half_first). Tonight's protocol round 1 is the spec act_grasp_v1. IK runs at the config's speed (calib/ik_real.json); a move the
servos cannot follow (tracking / cross-track abort, the arm holds) is retried once at half speed. Ctrl-C in the
terminal, "halt", Escape or the STOP button = e-stop (the arm holds its pose); "next" resumes from the current row.
"""

import argparse
import collections
import json
import queue
import sys
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import dataset_specs as D  # noqa: E402
import ikbridge as B  # noqa: E402
import record_from_hover as R  # noqa: E402
import schedule as S  # noqa: E402

PAGE = HERE / "collect_app.html"
ARM = [f"{m}.pos" for m in B.MOTORS[:5]]
DISPLAY_ROT = {"wrist": 180, "diagonal": 90}          # display only (live.html's convention); the dataset stays raw


# ---------------------------------------------------------------- hardware-free parts (tested)
class DemoJudge:
    """Follows a demo's recorded states: `done` once the piece is held, lifted and still (the protocol's 1 s hold), and
    verdict() = (keep?, reasons). Gripper readings close DOWN on this rig (check_dataset.py); `tcp_z` maps a state to
    the jaw's height above the board in mm."""

    def __init__(self, fps, tcp_z, still_s=1.0, still_deg=1.0, lift_mm=25.0, open_units=5.0, hold_units=2.0, min_s=3.0):
        self.fps, self.tcp_z = fps, tcp_z
        self.n_still, self.still_deg, self.lift_mm = max(2, int(still_s * fps)), still_deg, lift_mm
        self.open_units, self.hold_units, self.min_s = open_units, hold_units, min_s
        self.g, self.z, self.arm = [], [], []
        self.done = False

    def update(self, state):
        self.g.append(float(state["gripper.pos"]))
        self.z.append(float(self.tcp_z(state)))
        self.arm.append([float(state[k]) for k in ARM])
        self.done = self.done or not self._problems(self.n_still)

    def _problems(self, n_still):
        if len(self.g) < n_still:
            return ["too short"]
        g0, gmax, g = self.g[0], max(self.g), self.g[-1]
        out = []
        if gmax < g0 + self.open_units:
            out.append("the jaw never opened")
        elif g < g0 + self.hold_units:
            out.append("the jaw closed on nothing")
        elif g > gmax - self.open_units:
            out.append("the jaw did not close")
        if self.z[-1] - min(self.z) < self.lift_mm:
            out.append(f"not lifted {self.lift_mm:.0f} mm (only {self.z[-1] - min(self.z):.0f})")
        tail = np.asarray(self.arm[-n_still:])
        if (tail.max(0) - tail.min(0)).max() > self.still_deg:
            out.append("not still at the end")
        return out

    def verdict(self):
        """(keep, reasons): held, lifted, still for the last 0.5 s, at least min_s long."""
        out = self._problems(max(2, int(0.5 * self.fps)))
        if len(self.g) < self.min_s * self.fps:
            out.append(f"only {len(self.g) / self.fps:.1f} s")
        return not out, out


def wait_aligned(read_leader, read_follower, answer, fps, show=lambda gaps: None, check=lambda: None):
    """Free mode's start, as lelab's: nothing gates it, the operator only confirms the two arms are aligned. Until
    `answer()` returns a command, `show` sees the live signed gaps (leader - follower: how far the follower will jump when
    teleop starts). True on "next" (start teleop), False on anything else (leave free mode); `check` raises on an e-stop."""
    while True:
        check()
        c = answer()
        if c is not None:
            return c == "next"
        show(B.signed_gaps(read_leader(), read_follower()))
        time.sleep(1.0 / fps)


def queue_rows(rows, labels_path, order="half-first"):
    """The schedule rows still to record, minus the ones the dataset's labels already have."""
    done = S.recorded(labels_path)
    sel = S.half_first(rows) if order == "half-first" else rows
    return [r for r in sel if r["episode"] not in done]


def labels_path(spec):
    import os

    return Path(os.environ.get("HF_LEROBOT_HOME", "data/lerobot")) / spec["repo_id"] / "meta" / "episode_labels.csv"


def progress(spec):
    rows = D.spec_rows(spec)
    left = len(queue_rows(rows, labels_path(spec), spec.get("order", "half-first")))
    return {"name": spec["name"], "title": spec.get("title", spec["name"]), "repo_id": spec["repo_id"],
            "total": len(rows), "recorded": len(rows) - left, "left": left, "factors": spec.get("factors", {}),
            "judge": spec.get("judge", D.JUDGE), "episode_s": spec.get("episode_s", 20.0)}


VOICE_ALIASES = {"next": "next", "done": "done", "keep": "keep", "reject": "reject", "cancel": "cancel",
                 "centre": "centre", "halt": "stop", "stop": "stop", "end": "end", "start": "start", "free": "free"}


# ---------------------------------------------------------------- the session (state for the page, commands in)
class App:
    def __init__(self):
        self.cmds = queue.Queue()
        self.lock = threading.Lock()
        self.log = collections.deque(maxlen=60)
        self.rec_stop = threading.Event()
        self.estop = None             # the runner session's EStop, once it exists
        self.say_n = 0
        self.state = {"step": "starting", "row": None, "msg": "connecting to the arm...", "kept": 0, "total": 0,
                      "left": 0, "verdict": None, "countdown": 0, "cdhint": None, "say": None, "secs": 0.0,
                      "dataset": None, "free": False, "gaps": None, "tol": None, "log": []}

    # page-facing
    def snapshot(self):
        with self.lock:
            return {**self.state, "log": list(self.log)}

    def command(self, cmd, name=None):
        cmd = VOICE_ALIASES.get(cmd)
        if cmd is None:
            return False
        if cmd == "start":
            if not name or not D.spec_path(name).exists():
                return False
            cmd = f"start:{name}"
        if cmd == "stop" and self.state["step"] != "pick":
            if self.estop is not None:
                self.estop.trip()          # any IK move or teleop stops now; the arm holds
            self.rec_stop.set()
        if cmd in ("done", "end"):
            self.rec_stop.set()
        self.cmds.put(cmd)
        return True

    # engine-facing
    def set(self, **kw):
        with self.lock:
            self.state.update(kw)

    def note(self, *parts, **_):
        text = " ".join(str(p) for p in parts).strip()
        if text:
            with self.lock:
                self.log.append(time.strftime("%H:%M:%S ") + text)

    def say(self, text):
        self.say_n += 1
        self.set(say={"n": self.say_n, "text": text})
        self.note(text)

    def wait(self, allowed):
        while True:
            c = self.cmds.get()
            if c in allowed or ("start" in allowed and c.startswith("start:")):
                return c

    def take(self, allowed):
        """A waiting command in `allowed`, or None; the others waiting are dropped (polled by loops that cannot block)."""
        while True:
            try:
                c = self.cmds.get_nowait()
            except queue.Empty:
                return None
            if c in allowed:
                return c

    def pick(self):
        """Wait on the dataset picker; returns the chosen spec, or "free" (free mode)."""
        self.set(step="pick", row=None, dataset=None, verdict=None,
                 msg="choose a dataset to collect, or define a new one")
        if self.estop is not None and hasattr(self.estop, "reset"):
            self.estop.reset()                       # a STOP from the last dataset is not a Ctrl-C here
        self.drain()
        while True:
            try:
                c = self.cmds.get(timeout=0.2)
            except queue.Empty:
                if self.estop is not None and getattr(self.estop, "tripped", lambda: False)():
                    raise KeyboardInterrupt          # Ctrl-C at the dataset list: exit
                continue
            if c == "free":
                return "free"
            if c.startswith("start:"):
                if self.estop is not None and hasattr(self.estop, "reset"):
                    self.estop.reset()
                return D.load_spec(c.split(":", 1)[1])

    def drain(self):
        while not self.cmds.empty():
            self.cmds.get_nowait()

    def countdown(self, seconds=2.0, on=None, hint=None):
        """True unless cancelled ("cancel" / "halt") during the countdown before an arm motion. `on(cmd)` sees the other
        commands that arrive meanwhile (the review's keep / reject); `hint` replaces the overlay's usual line."""
        self.drain()
        t_end = time.time() + seconds
        self.set(cdhint=hint)
        try:
            while time.time() < t_end:
                self.set(countdown=round(t_end - time.time(), 1))
                try:
                    c = self.cmds.get(timeout=0.1)
                except queue.Empty:
                    continue
                if c in ("cancel", "stop"):
                    return False
                if on is not None:
                    on(c)
            return True
        finally:
            self.set(countdown=0, cdhint=None)


def describe(row):
    extra = f", knight faces {row['knight_faces']}" if row.get("knight_faces") else ""
    nb = "pawns on both sides" if row["neighbors"] == "left+right" else "no neighbours"
    return f"{row['color']} {row['piece']} on {row['square']}, offset {row['offset_5mm']}, {nb}{extra}"


# ---------------------------------------------------------------- the real-arm engine
class Engine:
    def __init__(self, app, a, session, follower, leader, dataset=None, feats=None, spec=None):
        self.app, self.a, self.s, self.f, self.leader, self.ds, self.feats = app, a, session, follower, leader, dataset, feats
        self.spec = spec
        from real.safety import SafetyAbort

        self.SafetyAbort = SafetyAbort
        twin, units = session.twin, session.driver.units
        self.tcp_z = lambda st: (twin.tcp_of(units.from_lerobot(st)[:5])[2] - twin.L.board_top) * 1000.0

    def ik(self, fn):
        """Run an IK step at the session's speed; if the servos cannot follow (tracking / cross-track abort: the arm
        holds where it stopped), try once more at half speed."""
        try:
            return fn()
        except self.SafetyAbort as e:
            if not str(e).startswith(("tracking error", "cross-track")) or self.s.estop.tripped():
                raise
            self.app.note(f"IK stopped ({e}); the arm holds. Trying once more at half speed")
            old, self.s.scale = self.s.scale, min(self.s.scale, 0.5)
            try:
                return fn()
            finally:
                self.s.scale = old

    def mirror(self):
        return R.leader_mirrors_ik(self.s, self.leader, self.a.leader_step_deg, out=self.app.note)

    def run(self, rows):
        app = self.app
        i = 0
        while i < len(rows):
            row = rows[i]
            app.set(row=row, left=len(rows) - i, verdict=None)
            try:
                kept = self.demo(row)
            except Exception as e:      # noqa: BLE001  an e-stop or any error ends the row, never the session
                app.set(step="stopped", msg=f"stopped: {str(e)[:160]}. {self.recover(e)}The arm holds. SPACE carries "
                                            "on with this row, END goes back to the dataset list")
                app.say("Stopped. The arm holds.")
                if app.wait({"next", "end"}) == "end":
                    return
                self.s.estop.reset()
                app.rec_stop.clear()
                continue
            if kept is None:            # "end": back to the dataset picker
                return
            if kept:
                i += 1
        app.set(step="finished", msg="every row of this round is recorded", left=0)
        app.say("All rows recorded.")

    def demo(self, row):
        """One row: True = kept, False = start the row over from SETUP, None = end this dataset. A rejected demo is
        redone straight from the hover over the same piece: the jaw opens, the arm lifts straight up, closes the jaw
        and hovers again (no ready pose, no new setup)."""
        app, s, f = self.app, self.s, self.f
        # SETUP (FREE MODE from here comes back to it)
        app.say(f"Next: {describe(row)}.")
        while True:
            app.set(step="setup", msg="place the pieces as shown, then press SPACE (the arm moves after a 2 s countdown)")
            c = app.wait({"next", "end", "free"})
            if c == "end":
                return None
            if c == "free":
                self.free()
                continue
            if app.countdown():
                break
        # FIND
        while True:
            app.set(step="moving", msg="finding the piece")
            p = B.find_piece(s, row["square"], row["piece"], log=app.note)
            if "offset_mm" in p:
                break
            app.set(step="setup", msg=f"the cameras see nothing on {row['square']}: place it and press SPACE, "
                                      "or CENTRE to hover over the square centre")
            app.say(f"Nothing found on {row['square']}.")
            c = app.wait({"next", "centre", "end"})
            if c == "end":
                return None
            if c == "centre":
                break
        redo = False
        while True:
            # HOVER (full speed, the leader moving with the arm); a redo goes straight up and back over the piece
            app.set(step="moving", msg="redo: opening the jaw, lifting straight up, hovering over the piece again"
                    if redo else "IK: closing the jaw and hovering over the piece (the leader moves with the arm)")
            try:
                with self.mirror():
                    if redo:                           # 30 mm above the hover height, so the hover is a real move
                        f.open_jaw(fps=self.a.fps)
                        self.ik(lambda: B.lift_clear(s, s.cfg.hover_height_m + 0.03))
                    f.close_jaw(self.a.fps)
                    self.ik(lambda: B.hover_over(s, p, wrist=True if self.a.wrist else None, log=app.note,
                                                 ready=not redo))
            except self.SafetyAbort as e:
                if not B.nothing_moved(e):
                    raise                              # the arm moved and stopped: the e-stop / tracking path
                f.hold()
                if redo:
                    return self.redo_failed(e)
                app.set(step="setup", msg=f"IK cannot hover there ({str(e)[:140]}). Nudge the piece toward the square "
                                          "centre, then press SPACE")
                app.say("I cannot reach that. Nudge the piece toward the centre.")
                return False
            except Exception as e:                     # noqa: BLE001  (a plan that fails or errors moves nothing)
                f.hold()
                if redo:
                    return self.redo_failed(e)
                if not B.nothing_moved(e):
                    raise
                app.set(step="setup", msg=f"IK cannot hover there ({str(e)[:140]}). Nudge the piece toward the square "
                                          "centre, then press SPACE")
                app.say("I cannot reach that. Nudge the piece toward the centre.")
                return False
            f.hold()
            # HAND-OVER
            app.set(step="hovered", msg="OPERATOR: take the leader (it is holding the arm's pose), then press SPACE")
            app.say("Hovering. Take the leader.")

            def ready(*_):
                if app.wait({"next", "end"}) == "end":
                    raise KeyboardInterrupt
                app.set(step="moving", msg="checking the match: keep holding the leader still")

            try:
                R.match_leader(self.leader, f, self.a.fps, self.a.leader_step_deg, self.a.tol_deg, self.a.tol_grip,
                               out=app.note, ask=ready, check=s.estop.check)
            except KeyboardInterrupt:
                return None
            # RECORDING
            judge = DemoJudge(self.a.fps, self.tcp_z, **self.spec.get("judge", D.JUDGE))
            app.rec_stop.clear()
            t0 = time.time()
            app.set(step="recording", msg="RECORDING: open, descend, grip until the jaws touch, lift ~5 cm, hold "
                                          "still (stops by itself, or D)", secs=0.0)
            app.say("Recording.")

            def stop():
                app.set(secs=round(time.time() - t0, 1))
                return app.rec_stop.is_set() or judge.done

            n, secs = R.teleop(s, f, self.leader, self.a.fps, self.spec.get("episode_s", 20.0), self.ds,
                               features=self.feats, max_speed=self.a.max_speed_deg_s, stop=stop, on_frame=judge.update)
            s.estop.check()
            keep, reasons = judge.verdict()
            s.event("demo_judged", dataset=self.spec["repo_id"], schedule_episode=int(row["episode"]), keep=keep,
                    reasons=reasons, frames=n, seconds=round(secs, 2))
            app.set(step="review", verdict={"keep": keep, "reasons": reasons, "frames": n, "secs": round(secs, 1),
                                            "fps": round(n / max(secs, 1e-6), 1)})
            app.say("Good demo." if keep else "Rejected: " + ", ".join(reasons) + ".")
            verdict = {"keep": keep}

            def show():
                app.set(msg="KEEP: setter, hold the piece; the jaw opens and the arm goes to the ready pose after the "
                            "countdown (K / R flips the verdict, C pauses)" if verdict["keep"] else
                            "REDO: if the piece is in the jaw, hold it, then put it back; the arm lifts and hovers over "
                            "it again after the countdown (K / R flips the verdict, C pauses)")

            def flip(c):
                if c in ("keep", "reject"):
                    verdict["keep"] = c == "keep"
                    app.set(verdict={**app.snapshot()["verdict"], "keep": verdict["keep"], "override": True})
                    show()

            show()
            while not app.countdown(self.a.reset_s, on=flip):
                app.set(msg="paused: SPACE carries on, K / R flips the verdict, END stops this dataset")
                while True:
                    c = app.wait({"next", "keep", "reject", "end"})
                    flip(c)
                    if c == "end":
                        self.ds.clear_episode_buffer()
                        return None
                    if c == "next":
                        break
                show()
            if not verdict["keep"]:
                self.ds.clear_episode_buffer()
                redo = True
                continue
            self.ds.save_episode()
            ep = self.ds.num_episodes - 1
            R.label_episode(self.ds.root, ep, row, n, self.a.fps, Path(s.rec.dir).name if s.rec else "")
            s.event("episode_saved", dataset=self.spec["repo_id"], episode_index=ep,
                    schedule_episode=int(row["episode"]), piece=row["piece"], color=row["color"], square=row["square"])
            app.set(kept=app.snapshot()["kept"] + 1)
            app.note(f"saved as dataset episode {ep} (CSV {row['episode']})")
            self.reset()
            return True

    def free(self):
        """FREE MODE, nothing recorded, as lelab's teleop: the leader goes limp (after a countdown: hold it), the page asks
        to align the two arms and shows how far apart they are, and SPACE starts teleop: the follower goes straight to
        wherever the leader is. D ends it: the arm holds, then lifts straight up and goes to the ready pose, clear of
        the cameras (C during that countdown: align and teleop again from where it is). STOP holds the arm."""
        app, s, f, a = self.app, self.s, self.f, self.a
        app.set(free=True, step="free_moving", verdict=None, gaps=None, tol={"deg": a.tol_deg, "grip": a.tol_grip},
                msg="FREE MODE: hold the leader, it goes limp after the countdown")
        app.say("Free mode.")
        try:
            if not app.countdown(2.0, hint="hold the leader: it goes limp"):
                return
            self.leader.bus.disable_torque()
            f.hold()
            while True:
                try:
                    if not self.free_align():
                        return
                    app.rec_stop.clear()
                    t0 = time.time()
                    app.set(step="free", gaps=None, secs=0.0,
                            msg="FREE TELEOP, nothing is recorded. D ends it (the arm then goes back to the ready pose)")
                    app.say("Teleop on.")

                    def stop():
                        app.set(secs=round(time.time() - t0, 1))
                        return app.rec_stop.is_set()

                    R.teleop(s, f, self.leader, a.fps, 3600, max_speed=a.max_speed_deg_s, stop=stop)
                    s.estop.check()
                    f.hold()
                    app.set(step="free_moving", msg="teleop off: put the leader down. The arm lifts straight up and "
                                                    "goes to the ready pose after the countdown (C: teleop again)")
                    if not app.countdown(3.0, hint="the arm goes to the ready pose. C: teleop again from here"):
                        continue
                    if self.free_to_ready():
                        return
                    app.note("no planned way back to the ready pose: teleop the arm clear, then D again")
                except Exception as e:  # noqa: BLE001  an e-stop or any error: the arm holds, free mode goes on
                    app.set(step="stopped", msg=f"stopped: {str(e)[:160]}. {self.recover(e)}The arm holds. SPACE: "
                                                "align and teleop again, LEAVE ends free mode")
                    app.say("Stopped. The arm holds.")
                    c = app.wait({"next", "end"})
                    s.estop.reset()
                    app.rec_stop.clear()
                    if c == "end":
                        return
        finally:
            self.hold_quietly()
            app.set(free=False, gaps=None)

    def free_to_ready(self):
        """Free mode's end pose; False if no plan gets there (nothing moved: the arm holds)."""
        self.app.set(step="free_moving", msg="free mode: the arm lifts straight up and goes to the ready pose")
        try:
            self.ik(lambda: B.to_ready(self.s))
        except Exception as e:                     # noqa: BLE001
            if not B.nothing_moved(e):
                raise
            self.app.note(f"  {str(e)[:120]}")
            return False
        finally:
            self.f.hold()
        return True

    def free_align(self):
        """The one check before teleop: the operator aligns the leader with the arm (live gaps on the page), then SPACE.
        False if they leave free mode instead."""
        app = self.app
        app.set(step="free_align", msg="make sure the LEADER and the FOLLOWER are ALIGNED (same pose), then press SPACE: "
                                       "the follower goes straight to the leader, as in lelab. LEAVE ends free mode")
        app.say("Align the leader with the arm, then press space.")
        app.drain()

        def show(gaps):
            app.set(gaps={k.removesuffix(".pos"): round(g, 1) for k, g in gaps.items()})

        return wait_aligned(self.leader.get_action, self.f.read, lambda: app.take({"next", "end", "cancel"}),
                            self.a.fps, show, check=self.s.estop.check)

    def recover(self, e):
        """After an e-stop or an error: the episode being recorded is dropped, an arm whose USB link dropped is opened
        again (it re-enumerates within a second), and the follower holds where it is. Returns what happened, for the
        page (empty after a plain e-stop)."""
        if not isinstance(e, self.SafetyAbort):
            traceback.print_exc()
        out = []
        if self.ds is not None:
            try:
                self.ds.clear_episode_buffer()
            except Exception as e2:            # noqa: BLE001
                out.append(f"could not drop the unfinished episode ({str(e2)[:80]})")
        for name, bus in (("follower", self.f.robot.bus), ("leader", self.leader.bus)):
            if not B.port_ok(bus):
                ok = B.reopen(bus)
                self.app.note(f"the {name}'s USB link dropped: " + ("reconnected" if ok else "still gone"))
                out.append(f"the {name}'s USB link dropped and " + ("is reconnected" if ok else
                                                                     "is still gone: check its cable and power"))
        self.hold_quietly()
        return "".join(x + ". " for x in out)

    def hold_quietly(self):
        try:
            self.f.hold()
        except Exception as e:                 # noqa: BLE001  (an arm that does not answer holds its last goal anyway)
            self.app.note(f"cannot read the follower ({str(e)[:80]})")

    def redo_failed(self, e):
        self.app.note(f"no straight redo ({str(e)[:120]}): full reset, then this row again")
        self.reset()
        return False

    def reset(self):
        """The full reset: the jaw opens into the setter's hand, straight up, then the ready pose (clear of the cameras)."""
        app, s, f = self.app, self.s, self.f
        app.set(step="moving", msg="reset: opening the jaw, lifting clear, going to the ready pose")
        try:
            with self.mirror():
                f.open_jaw(fps=self.a.fps)
                self.ik(lambda: B.clear_board(s))
        except Exception as e:                     # noqa: BLE001
            if not B.nothing_moved(e):
                raise
            self.leader.bus.disable_torque()
            app.set(step="manual", msg=f"no clear way up ({str(e)[:120]}): hold the leader, lift the arm clear "
                                       "by hand, then press SPACE")
            app.say("Lift the arm clear by hand.")
            app.rec_stop.clear()
            R.teleop(s, f, self.leader, self.a.fps, 600, max_speed=self.a.max_speed_deg_s,
                     stop=lambda: not app.cmds.empty() and app.cmds.get() == "next")
        f.hold()


# ---------------------------------------------------------------- the web server
def serve(app, port, rig=None):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                return self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")   # edits show on reload
            if self.path == "/state":
                return self._send(200, json.dumps(app.snapshot()).encode(), "application/json")
            if self.path == "/datasets":
                return self._send(200, json.dumps({"datasets": [progress(sp) for sp in D.list_specs()],
                                                   "choices": {**D.CHOICES, "judge": D.JUDGE}}).encode(),
                                  "application/json")
            if self.path.startswith("/cam/"):
                return self._mjpeg(self.path[5:])
            self._send(404, b"not found", "text/plain")

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0))
            body = json.loads(self.rfile.read(n) or b"{}")
            if self.path == "/cmd":
                ok = app.command(body.get("cmd", ""), body.get("name"))
                return self._send(200 if ok else 400, json.dumps({"ok": ok}).encode(), "application/json")
            if self.path in ("/datasets/preview", "/datasets"):
                try:
                    spec, rows = D.create_spec(body.get("name", ""), body.get("title", ""), body.get("factors", {}),
                                               body.get("judge"), body.get("episode_s", 20.0),
                                               write=self.path == "/datasets")
                except (ValueError, KeyError, TypeError) as e:
                    return self._send(400, json.dumps({"error": str(e)}).encode(), "application/json")
                per_block = collections.Counter((r["piece"], r["color"]) for r in rows)
                out = {"spec": spec, "rows": len(rows), "blocks": len(per_block),
                       "minutes": round(len(rows) * 1.75), "sample": rows[:12]}
                if self.path == "/datasets":
                    app.note(f"new dataset {spec['name']}: {len(rows)} demos")
                return self._send(200, json.dumps(out).encode(), "application/json")
            self._send(404, b"not found", "text/plain")

        def _mjpeg(self, name):
            import cv2

            if rig is None or name not in rig:
                return self._send(404, b"no such camera", "text/plain")
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            rot = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180}.get(DISPLAY_ROT.get(name, 0))
            try:
                while True:
                    try:
                        rgb = rig[name].latest(raw=True)
                    except Exception:      # noqa: BLE001  (a camera hiccup must not end the stream)
                        time.sleep(0.1)
                        continue
                    h, w = rgb.shape[:2]
                    bgr = cv2.cvtColor(cv2.resize(rgb, (640, int(640 * h / w))), cv2.COLOR_RGB2BGR)
                    bgr = cv2.rotate(bgr, rot) if rot is not None else bgr
                    ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
                    if ok:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg.tobytes() + b"\r\n")
                    time.sleep(1 / 15)
            except (BrokenPipeError, ConnectionResetError):
                pass

    srv = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True, name="collect-app-http").start()
    return srv


# ---------------------------------------------------------------- the page without hardware (rehearsal, UI checks)
def ui_only(app, spec, rows):
    """Walks the same steps with no hardware, so the page and the voice commands can be tried. Saves nothing."""
    i = 0
    while i < len(rows):
        row = rows[i]
        app.set(row=row, left=len(rows) - i, step="setup", verdict=None,
                msg="place the pieces as shown, then say NEXT (rehearsal: nothing moves, nothing is saved)")
        app.say(f"Next: {describe(row)}.")
        c = app.wait({"next", "end", "free"})
        if c == "end":
            return
        if c == "free":
            ui_free(app, argparse.Namespace(tol_deg=6.0, tol_grip=15.0))
            continue
        if not app.countdown():
            continue
        app.set(step="moving", msg="(rehearsal) IK hovering")
        time.sleep(1.5)
        app.set(step="hovered", msg="OPERATOR: take the leader (it is holding the arm's pose), then say NEXT")
        app.say("Hovering. Take the leader.")
        if app.wait({"next", "end"}) == "end":
            return
        app.rec_stop.clear()
        app.set(step="recording", msg="RECORDING (rehearsal): say DONE", secs=0.0)
        app.say("Recording.")
        t0 = time.time()
        while not app.rec_stop.is_set() and time.time() - t0 < spec.get("episode_s", 20.0):
            app.set(secs=round(time.time() - t0, 1))
            time.sleep(0.1)
        keep = (i % 3) != 2
        app.set(step="review", verdict={"keep": keep, "reasons": [] if keep else ["not lifted 25 mm (only 8)"],
                                        "frames": 300, "secs": 10.0, "fps": 30.0},
                msg="SETTER: hold the piece in the jaw, then say NEXT. KEEP / REJECT overrides the verdict")
        app.say("Good demo, keeping it." if keep else "Rejecting: not lifted.")
        while True:
            c = app.wait({"next", "keep", "reject", "end"})
            if c == "end":
                return
            if c != "next":
                keep = c == "keep"
                app.set(verdict={**app.snapshot()["verdict"], "keep": keep, "override": True})
                continue
            if app.countdown():
                break
        if keep:
            app.set(kept=app.snapshot()["kept"] + 1)
            i += 1
        app.set(step="moving", msg="(rehearsal) reset")
        time.sleep(1.0)


def ui_free(app, a):
    """Free mode with no hardware: the align step shows a simulated leader off the arm's pose, then "teleop"."""
    app.set(free=True, step="free_moving", gaps=None, tol={"deg": a.tol_deg, "grip": a.tol_grip},
            msg="FREE MODE (rehearsal): hold the leader, it goes limp after the countdown")
    app.say("Free mode.")
    arm = {f"{m}.pos": 0.0 for m in B.MOTORS}
    leader = dict(zip(arm, [4.0, -18.0, 2.5, -3.0, 1.0, 9.0]))
    try:
        if not app.countdown(2.0, hint="hold the leader: it goes limp"):
            return
        while True:
            app.set(step="free_align", msg="make sure the LEADER and the FOLLOWER are ALIGNED (same pose), then press "
                                           "SPACE: the follower goes straight to the leader, as in lelab (rehearsal)")
            app.say("Align the leader with the arm, then press space.")
            app.drain()

            def show(gaps):
                app.set(gaps={k.removesuffix(".pos"): round(g, 1) for k, g in gaps.items()})

            if not wait_aligned(lambda: leader, lambda: arm, lambda: app.take({"next", "end", "cancel"}), 15.0, show):
                return
            app.rec_stop.clear()
            app.set(step="free", gaps=None, secs=0.0, msg="FREE TELEOP (rehearsal), nothing is recorded. D ends it")
            app.say("Teleop on.")
            t0 = time.time()
            while not app.rec_stop.is_set():
                app.set(secs=round(time.time() - t0, 1))
                time.sleep(0.1)
            app.set(step="free_moving", msg="teleop off: put the leader down. The arm goes to the ready pose after "
                                            "the countdown (C: teleop again)")
            if app.countdown(3.0, hint="the arm goes to the ready pose. C: teleop again from here"):
                time.sleep(1.0)
                return
    finally:
        app.set(free=False, gaps=None)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--leader-port")
    ap.add_argument("--leader-id")
    ap.add_argument("--port", type=int, default=8010)
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--max-step-deg", type=float, default=1.5, help="jaw open / close ramps, per 1/30 s")
    ap.add_argument("--leader-step-deg", type=float, default=1.0)
    ap.add_argument("--tol-deg", type=float, default=6.0)
    ap.add_argument("--tol-grip", type=float, default=15.0)
    ap.add_argument("--max-speed-deg-s", type=float, help="teleop speed limit (default none, like lelab)")
    ap.add_argument("--wrist", action="store_true")
    ap.add_argument("--reset-s", type=float, default=4.0, help="review countdown before the automatic reset")
    stage = ap.add_mutually_exclusive_group(required=True)
    stage.add_argument("--ui-only", action="store_true", help="rehearse the page and voice commands, no hardware")
    stage.add_argument("--i-am-at-the-robot", action="store_true")
    a = ap.parse_args(argv)

    app = App()
    if a.ui_only:
        app.estop = type("E", (), {"trip": lambda self: app.note("(rehearsal e-stop)")})()
        serve(app, a.port)
        print(f"rehearsal (no hardware): http://localhost:{a.port}")
        try:
            while True:
                spec = app.pick()
                if spec == "free":
                    ui_free(app, a)
                    continue
                rows = queue_rows(D.spec_rows(spec), labels_path(spec), spec.get("order", "half-first"))
                app.set(dataset=spec["name"], kept=0, total=len(rows))
                ui_only(app, spec, rows)
        except KeyboardInterrupt:
            return
    if not (a.leader_port and a.leader_id):
        ap.error("--i-am-at-the-robot needs --leader-port and --leader-id")
    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

    feats = B.features()
    leader = SO101Leader(SO101LeaderConfig(port=a.leader_port, id=a.leader_id))
    leader.connect()
    s = B.open_session()
    srv = None
    try:
        app.estop = s.estop
        follower = B.Follower(s, a.max_step_deg)
        srv = serve(app, a.port, s.rig)
        print(f"\n  open http://localhost:{a.port}   (IK speed x{s.scale:g}; Ctrl-C here = e-stop; at the dataset list it exits)\n")
        while True:
            spec = app.pick()
            try:
                if spec == "free":
                    Engine(app, a, s, follower, leader).free()
                    continue
                rows = queue_rows(D.spec_rows(spec), labels_path(spec), spec.get("order", "half-first"))
                app.set(dataset=spec["name"], kept=0, total=len(rows))
                app.note(f"collecting {spec['name']}: {len(rows)} demos to go")
                dataset = R.open_dataset(spec["repo_id"], int(a.fps), feats)
                try:
                    Engine(app, a, s, follower, leader, dataset, feats, spec).run(rows)
                finally:
                    dataset.finalize()
                    app.note(f"{spec['name']} closed and saved")
            except Exception as e:     # noqa: BLE001  whatever fails, the app stays up: back to the dataset list
                traceback.print_exc()
                app.note(f"ERROR, back to the dataset list: {str(e)[:200]}")
                for bus in (follower.robot.bus, leader.bus):
                    if not B.port_ok(bus):
                        app.note("a USB link dropped: " + ("reconnected" if B.reopen(bus) else "still gone"))
    finally:
        leader.disconnect()            # the leader goes limp: hold it
        s.close()                      # the follower keeps its torque
        if srv is not None:
            srv.shutdown()


if __name__ == "__main__":
    main()
