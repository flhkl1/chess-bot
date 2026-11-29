"""[CORE] Grip check (log only): after the jaw closes, is a piece between the jaws or did it close on nothing? (user: YES 2026-11-24, LOG-ONLY first under the watch-it-fail rule: this never stops the arm.)

ONE streaming state machine (`GripWatch`) fed with (t, gripper command, gripper measurement[, Present_Load]) per tick. The real recorder feeds it the replayer's ticks; `analyse_trace` replays a recorded
joints.jsonl through the same machine (offline calibration and tests); the simulator feeds it the sim jaw angle (`sim_params`). Smaller = more closed in both unit systems. Events:

  grip_close    at the end of the closing: verdict "holding" (the jaw stalled while the command kept closing, at a plausible piece width), "nothing" (the jaw followed the command all the way to its closed
                end) or "false_contact" (it stalled at a nearly open angle: 15:36, the contact detector held the jaw open); with the stall reading and the lead of the measurement over the command.
  grip_lost     while carrying, the jaw closed further than at the stall by `loss` (a piece squirting out closes the jaw: 15:32).
  grip_hold_end at the release: the drift of the jaw while carrying, `stable`, `lost`, and the mean load when it was given.

Calibrated on the Nov 21 runs (runs/*/joints.jsonl: gripper cmd and meas in the real gripper_map units, rad). Those logs have NO Present_Load, so the load is only logged (the Recorder's `telemetry_every` now
records it), never used in the verdict until real telemetry runs exist. Real numbers behind the constants: closed on nothing ends at meas -0.161 (14:18, 15:17, 16:06, 16:20); held pieces stall between -0.111
(knight) and -0.023 (queen): pawn -0.086, rook -0.063, bishop -0.046, king -0.032; the false contact stalled at +0.091. KNOWN LIMIT: 15:47 stalled at the queen's width (-0.028) and held it through the carry, yet the
camera says the queen never left d5: the jaw position alone cannot tell that from a hold; the load or the after-lift wrist check (ik_chess.real.lift_check) is needed."""
from __future__ import annotations

import json
from collections import deque
from dataclasses import dataclass, field


@dataclass(frozen=True)
class GripParams:
    closed: float            # reading with the jaw fully closed on nothing
    w_min: float             # a stall at or below this is the jaw nearly closed: not a piece
    w_max: float             # a stall at or above this is the jaw nearly open: a false contact, not a piece
    stall_lead: float        # the measurement is this far above (more open than) the command while the jaw is stalled on a piece
    stall_flat: float        # the measurement moved less than this over `stall_s`
    start_margin: float      # a closing is only started from a jaw at least this far above `closed`
    nothing_margin: float    # without a stall, a jaw within this of `closed` that follows the command is closed on nothing
    nothing_follow: float    # ... following = |command - measurement| below this
    drop_min: float          # the command fell by this much within `close_s`: a closing has begun
    loss: float              # the jaw closed this much further than at the stall while carrying: the piece left the jaws
    drift_ok: float          # carry drift (max - min of the measurement) above this is reported as unstable
    open_step: float         # the command exceeds the stall reading by this: the plan opens the jaw (release)
    stall_s: float = 0.3
    close_s: float = 0.4


# the REAL gripper (gripper_map units, rad): see the module docstring for the numbers
REAL_PARAMS = GripParams(closed=-0.161, w_min=-0.14, w_max=0.04, stall_lead=0.03, stall_flat=0.004, start_margin=0.05, nothing_margin=0.025, nothing_follow=0.02, drop_min=0.05, loss=0.03, drift_ok=0.015, open_step=0.02)
PIECE_LOST_MARGIN = 0.08       # rad, the SIM gripper's units: the jaw closing this far beyond the angle it held the piece at means the piece is gone (the value PR #201's in-transit monitor uses)


def piece_lost(jaw_q, g_hold, margin=PIECE_LOST_MARGIN):
    """THE shared 'the piece left the jaws' predicate: the measured jaw angle is `margin` beyond (more closed than) the angle it held the piece at (measured after the close). The after-close check (GripWatch,
    margin `GripParams.loss`) and PR #201's in-transit monitor (`piece_lost_monitor`) both call THIS, so there is one definition and one threshold per unit system."""
    return jaw_q < g_hold - margin


def sim_params(g_closed, g_nothing, g_open):
    """Params for the SIMULATED gripper in ITS jaw angle (rad; the sim jaw opens towards larger angles), from the jaw model: `g_closed` the jaw angle at a 0 mm gap, `g_nothing` the angle at the 4 mm gap the sim calls
    'closed on nothing' (Skills.g_for_gap), `g_open` the angle at the widest piece's opening. The thresholds scale with the span so that a real-sized piece (4-60 mm) maps inside it."""
    span = max(g_open - g_closed, 1e-6)
    return GripParams(closed=g_closed, w_min=g_nothing, w_max=g_open, stall_lead=0.02, stall_flat=0.003, start_margin=0.1 * span, nothing_margin=0.01, nothing_follow=0.02,
                      drop_min=0.1 * span, loss=PIECE_LOST_MARGIN, drift_ok=0.05, open_step=0.1)


@dataclass
class GripWatch:
    p: GripParams = REAL_PARAMS
    _hist: deque = field(default_factory=lambda: deque(maxlen=64))
    _state: str = "idle"
    _t0: float = 0.0
    _cmd_min: float = 9.0
    _stall: float | None = None
    _hold_t: float = 0.0
    _lost: bool = False
    _loads: list = field(default_factory=list)
    _armed: bool = True
    n_closes: int = 0

    def _past(self, t, secs):
        for ht, hc, hm in self._hist:
            if t - ht <= secs:
                return ht, hc, hm
        return None

    def update(self, t, cmd, meas, load=None):
        """Feed one tick -> a list of event dicts (usually empty). Never raises: a log-only check must never disturb the run."""
        try:
            return self._update(float(t), float(cmd), float(meas), None if load is None else float(load))
        except Exception:          # noqa: BLE001
            return []

    def _update(self, t, cmd, meas, load):
        p, out = self.p, []
        self._hist.append((t, cmd, meas))
        if self._state == "idle":
            old = self._past(t, p.close_s)
            if not self._armed and old is not None and cmd - old[1] >= p.drop_min:
                self._armed = True                                # the command opened again: the next fall is a new closing (a jaw held at a false contact would otherwise re-trigger on every tick)
            if self._armed and old is not None and old[1] - cmd >= p.drop_min and meas > p.closed + p.start_margin:
                self._state, self._t0, self._cmd_min, self._stall, self._loads = "closing", old[0], cmd, None, []
        if self._state == "closing":
            self._cmd_min = min(self._cmd_min, cmd)
            was = self._past(t, p.stall_s)
            lead_ok = cmd < meas - p.stall_lead
            flat = was is not None and t - was[0] >= 0.8 * p.stall_s and abs(meas - was[2]) < p.stall_flat
            # soft pads keep compressing after contact (15:32: 0.2 deg per tick), so "flat" alone never fires: the jaw advancing at < 40 % of the commanded advance also counts as stalled
            slow = was is not None and t - was[0] >= 0.8 * p.stall_s and (was[1] - cmd) > p.stall_flat and (was[2] - meas) < 0.4 * (was[1] - cmd)
            stalled = lead_ok and (flat or slow)
            if stalled:
                self._stall = meas
                verdict = "holding" if p.w_min < meas < p.w_max else ("nothing" if meas <= p.w_min else "false_contact")
                out.append(dict(event="grip_close", verdict=verdict, stall=round(meas, 4), cmd=round(cmd, 4), lead=round(meas - cmd, 4), t_close=round(t - self._t0, 2)))
                self.n_closes += 1
                if verdict == "holding":
                    self._state, self._hold_t, self._lost, self._loads = "holding", t, False, []
                else:
                    self._state, self._armed = "idle", False
            elif cmd <= p.closed + 1e-3 and t - self._t0 > 0.2:
                # the command has reached the jaw's closed end without a stall being seen (the SIM jaw: its pads compress and creep, and the sim's own close loop decides at this moment): decide on where the jaw is NOW
                lead = meas - cmd
                verdict = "holding" if (lead >= p.stall_lead and p.w_min < meas < p.w_max) else ("false_contact" if meas >= p.w_max else "nothing")
                out.append(dict(event="grip_close", verdict=verdict, stall=round(meas, 4) if verdict == "holding" else None, cmd=round(cmd, 4), lead=round(lead, 4), t_close=round(t - self._t0, 2), at="floor"))
                self.n_closes += 1
                if verdict == "holding":
                    self._stall, self._state, self._hold_t, self._lost, self._loads = meas, "holding", t, False, []
                else:
                    self._state, self._armed = "idle", False
            elif cmd <= self._cmd_min + 1e-9 and t - self._t0 > 0.3 and abs(cmd - meas) < p.nothing_follow and meas <= p.closed + p.nothing_margin:
                out.append(dict(event="grip_close", verdict="nothing", stall=None, cmd=round(cmd, 4), lead=round(meas - cmd, 4), t_close=round(t - self._t0, 2)))
                self.n_closes += 1
                self._state, self._armed = "idle", False
        elif self._state == "holding":
            if load is not None:
                self._loads.append(load)
            if cmd > self._stall + p.open_step:                 # the command passes the stall reading (it was below it, squeezing): the plan opens the jaw, release
                body = [m for tt, c, m in self._hist if self._hold_t + 0.5 <= tt <= t - 0.3]          # not the first 0.5 s (the squeeze settles) nor the last 0.3 s (the jaw is already opening)
                drift = (max(body) - min(body)) if body else 0.0
                out.append(dict(event="grip_hold_end", stall=round(self._stall, 4), drift=round(drift, 4), stable=bool(drift <= p.drift_ok and not self._lost), lost=bool(self._lost),
                                hold_s=round(t - self._hold_t, 2), load_mean=None if not self._loads else round(sum(self._loads) / len(self._loads), 1)))
                self._state = "idle"
            elif not self._lost and piece_lost(meas, self._stall, p.loss) and t - self._hold_t > 0.3:
                self._lost = True
                out.append(dict(event="grip_lost", stall=round(self._stall, 4), meas=round(meas, 4), t_hold=round(t - self._hold_t, 2)))
        return out


def analyse_trace(rows, params: GripParams = REAL_PARAMS):
    """Replay recorded joints.jsonl rows ({"t", "cmd": [6], "meas": [6], optional "load": [6]}) through the watch -> the events the live check would have logged."""
    w = GripWatch(params)
    ev = []
    for r in rows:
        load = None if "load" not in r else r["load"][5]
        ev += w.update(r["t"], r["cmd"][5], r["meas"][5], load)
    return ev


def analyse_file(path, params: GripParams = REAL_PARAMS):
    with open(path) as fh:
        return analyse_trace([json.loads(line) for line in fh if line.strip()], params)
