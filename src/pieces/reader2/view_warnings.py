"""Plain, user-facing warnings when a reading is outside what the reader can vouch for (user, 2026-11-24: "if something is too bad, you should just warn us").
Every message is a full sentence starting with the verdict, so it can go straight into a runner log or a UI:
  view too steep / reading not trusted: ...      camera elevation above the calibrated range (>= 75 deg: no calibration data exists; apply_view_aware reports 'uncalibrated: probe')
  reading not trusted: ...                       board confidence below the gate (squares below p 0.97 go to the wrist probe)
  orientation not determined: ...                no rotation reaches the gate even with the rank-layout cue (abstain, never a confident guess)"""
import logging

STEEP_DEG = 75.0
GATE = 0.9


def view_warnings(elevation, info, board_conf=None, n_probe=None, gate=GATE, steep_deg=STEEP_DEG):
    """info = the dict returned by calibrate.apply_view_aware; board_conf = the fused/board confidence (or None); n_probe = squares below the per-square gate."""
    out = []
    if not info.get("trusted", True):
        if elevation is None:
            out.append(f"reading not trusted: {info.get('reason', 'uncalibrated')}")
        else:
            out.append(f"view too steep / reading not trusted: camera elevation {elevation:.0f} deg is above the calibrated range (< {steep_deg:.0f} deg); {info.get('reason', 'uncalibrated: probe')}")
    if board_conf is not None and board_conf < gate:
        msg = f"reading not trusted: board confidence {board_conf:.2f} is below the gate {gate:.2f}"
        if n_probe is not None:
            msg += f"; {n_probe} squares go to the wrist probe"
        out.append(msg)
    return out


def orientation_warnings(oriented_conf, gate=GATE):
    best = max(oriented_conf)
    if best < gate:
        return [f"orientation not determined: the best of the four rotations has confidence {best:.2f}, below the gate {gate:.2f}; the reading is not trusted until a1 is known"]
    return []


def log_warnings(msgs, logger=None):
    lg = logger or logging.getLogger("perception.reader")
    for m in msgs:
        lg.warning("%s", m)
    return msgs


def reading_warnings(probs, elevation, info, oriented_conf=None, thr=0.97, gate=GATE):
    """All warnings for one reading: what a ViewRead builder should put in ViewRead.warnings (and the bridge then logs).
    probs (64,13) calibrated; board confidence = product of the per-square top probabilities; n_probe = squares below thr."""
    import numpy as np

    top = np.asarray(probs).max(-1)
    bc = float(np.exp(np.log(np.clip(top, 1e-12, 1)).sum()))
    msgs = view_warnings(elevation, info, board_conf=bc, n_probe=int((top < thr).sum()), gate=gate)
    if oriented_conf is not None:
        msgs += orientation_warnings(oriented_conf, gate=gate)
    return msgs
