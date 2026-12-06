#!/usr/bin/env python3
"""One watchable video per runner session: the three camera recordings of runs/<stamp>/ (overhead, side = `diagonal`,
wrist; raw mp4v from ik_chess/real/recorder.py) tiled 2x2 with an info panel that follows the run's own logs: the
current plan / move, the joint phase, the tracking error (commanded - measured, deg) per joint and the last events.
H.264 (PyAV, libx264) so it plays in a browser; written next to the recordings as montage.mp4.

  .venv/bin/python scripts/long_arm/montage.py runs/20261203_204318 [runs/... ...] [--crf 28] [--speed 1]
--speed 2: twice as fast (every other frame). Skips a run whose montage is newer than its videos.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

TILE = (640, 360)
VIEWS = (("overhead", "overhead"), ("diagonal", "side"), ("wrist", "wrist"))
JOINTS = ("pan", "lift", "elbow", "wflex", "roll", "grip")


def _jsonl(p: Path):
    if not p.exists():
        return []
    out = []
    for line in p.open():
        try:
            out.append(json.loads(line))
        except ValueError:
            pass
    return out


def _event_text(e):
    k = e.get("event", "?")
    for key in ("name", "move", "square", "why", "phase", "mode"):
        if e.get(key) not in (None, ""):
            v = e[key]
            k += f" {key}={v}" if key in ("why", "mode") else f" {v}"
    if "ok" in e:
        k += " ok" if e["ok"] else " FAILED"
    return k[:70]


def info_panel(run, t, events, jt, cmd, meas, phase):
    img = np.full((TILE[1], TILE[0], 3), 24, np.uint8)
    put = lambda s, y, c=(230, 230, 230), sc=0.5: cv2.putText(img, s, (10, y), cv2.FONT_HERSHEY_SIMPLEX, sc, c, 1, cv2.LINE_AA)
    put(f"{run}   t = {t:6.1f} s", 22, (0, 220, 255), 0.6)
    past = [e for e in events if e.get("t", 0) <= t]
    plan = next((e for e in reversed(past) if e.get("event") == "plan"), None)
    put(f"plan: {plan.get('name', '?') if plan else '-'}", 46)
    y = 70
    if len(jt):
        i = int(np.clip(np.searchsorted(jt, t) - 1, 0, len(jt) - 1))
        put(f"phase: {phase[i]}", y)
        y += 20
        err = np.degrees(np.asarray(cmd[i]) - np.asarray(meas[i]))
        for j, name in enumerate(JOINTS[:5]):
            e = float(err[j])
            w = int(min(abs(e), 10.0) / 10.0 * 200)
            col = (80, 200, 80) if abs(e) < 2 else (0, 200, 255) if abs(e) < 5 else (60, 60, 255)
            put(f"{name:5s} {e:+6.1f} deg", y + 4, sc=0.45)
            cv2.rectangle(img, (150, y - 8), (150 + w, y + 4), col, -1)
            y += 18
        put("cmd - meas (bar full = 10 deg)", y + 4, (150, 150, 150), 0.4)
        y += 24
    for e in past[-7:]:
        put(f"{e.get('t', 0):6.1f} {_event_text(e)}", y, (200, 200, 200), 0.42)
        y += 17
    return img


def montage(run: Path, crf=28, speed=1):
    import av
    caps = {}
    for name, label in VIEWS:
        p = run / f"{name}.mp4"
        if p.exists():
            c = cv2.VideoCapture(str(p))
            if c.isOpened() and c.get(cv2.CAP_PROP_FRAME_COUNT) > 0:
                caps[name] = (c, label)
    if not caps:
        return None
    fps = float(next(iter(caps.values()))[0].get(cv2.CAP_PROP_FPS) or 15.0)
    n = int(max(c.get(cv2.CAP_PROP_FRAME_COUNT) for c, _ in caps.values()))
    events = _jsonl(run / "events.jsonl")
    rows = _jsonl(run / "joints.jsonl")
    jt = np.array([r["t"] for r in rows]) if rows else np.zeros(0)
    cmd = [r["cmd"] for r in rows]
    meas = [r["meas"] for r in rows]
    phase = [r.get("phase", "") for r in rows]
    out = run / "montage.mp4"
    tmp = run / "montage.tmp.mp4"
    box = av.open(str(tmp), "w")
    st = box.add_stream("libx264", rate=int(round(fps)))
    st.width, st.height, st.pix_fmt = TILE[0] * 2, TILE[1] * 2, "yuv420p"
    st.options = {"crf": str(crf), "preset": "veryfast"}
    last = {name: np.zeros((TILE[1], TILE[0], 3), np.uint8) for name, _ in VIEWS}
    for k in range(n):
        for name, (c, label) in caps.items():
            ok, bgr = c.read()
            if ok:
                tile = cv2.resize(bgr, TILE, interpolation=cv2.INTER_AREA)
                cv2.putText(tile, label, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
                last[name] = tile
        if k % speed:
            continue
        t = k / fps
        panel = info_panel(run.name, t, events, jt, cmd, meas, phase)
        frame = np.vstack([np.hstack([last["overhead"], last["diagonal"]]), np.hstack([last["wrist"], panel])])
        for pkt in st.encode(av.VideoFrame.from_ndarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB), format="rgb24")):
            box.mux(pkt)
    for pkt in st.encode():
        box.mux(pkt)
    box.close()
    for c, _ in caps.values():
        c.release()
    tmp.replace(out)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--crf", type=int, default=28)
    ap.add_argument("--speed", type=int, default=1)
    ap.add_argument("--force", action="store_true")
    a = ap.parse_args(argv)
    for r in a.runs:
        run = Path(r)
        vids = list(run.glob("*.mp4"))
        vids = [v for v in vids if not v.name.startswith("montage")]
        m = run / "montage.mp4"
        if not vids:
            print(f"{run}: no videos")
            continue
        if m.exists() and not a.force and m.stat().st_mtime > max(v.stat().st_mtime for v in vids):
            print(f"{run}: montage up to date")
            continue
        out = montage(run, a.crf, a.speed)
        print(f"{run}: {out} ({out.stat().st_size / 1e6:.1f} MB)" if out else f"{run}: nothing to tile")


if __name__ == "__main__":
    main()
