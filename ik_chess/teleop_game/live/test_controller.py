#!/usr/bin/env python3
"""Headless check of robot_teleop.py on the robot PC (no browser): start it, wait for its hello, push the stick for a while,
print what came back (status, frames per camera), then send bye. Dry by default; nothing in a dry run commands a servo.
  python3 test_controller.py [--live] [--secs 2] [--mv 0,0.5,0]"""
import argparse, json, os, struct, subprocess, sys, threading, time
from pathlib import Path
ap = argparse.ArgumentParser(); ap.add_argument("--live", action="store_true"); ap.add_argument("--secs", type=float, default=2.0)
ap.add_argument("--mv", default="0,0.5,0"); ap.add_argument("--grip", action="store_true"); ap.add_argument("--wait", type=float, default=150); ap.add_argument("--slow", action="store_true"); ap.add_argument("--updown", action="store_true"); ap.add_argument("--downup", action="store_true"); ap.add_argument("--night", type=float, default=0, help="night view on for this many s (frames saved to --save), then off")
ap.add_argument("--save", default=str(Path.home() / "Desktop/chess/teleop_game/night_check"))
ap.add_argument("--seq", default="", help="segments mv:secs;mv:secs, e.g. 0,0,1:1;0,1,0:1")
a = ap.parse_args()
repo = Path.home() / "Desktop/chess/chess-bot-long-arm"
p = subprocess.Popen([str(repo / "scripts/long_arm/ik_py.sh"), str(Path(__file__).resolve().parent / "robot_teleop.py")] + ([] if a.live else ["--dry"]),
                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=sys.stderr)
msgs, frames, lock, last_jpg = [], {}, threading.Lock(), {}
hello = threading.Event()
def pump():
    while True:
        h = p.stdout.read(5)
        if len(h) < 5:
            return
        k, n = h[:1], struct.unpack(">I", h[1:])[0]
        b = p.stdout.read(n)
        if k == b"S":
            m = json.loads(b)
            with lock:
                msgs.append((time.time(), m))
            if m.get("t") == "hello":
                hello.set()
            if m.get("t") in ("log", "fatal"):
                print("  <", m.get("msg") or m.get("why"), flush=True)
        else:
            i, t, w, hh, ow, oh = struct.unpack(">BdHHHH", b[:17])
            f = frames.setdefault(i, [0, 0, 0.0, (w, hh, ow, oh)]); f[0] += 1; f[1] += len(b) - 17; f[2] = time.time() - t
            last_jpg[i] = b[17:]
threading.Thread(target=pump, daemon=True).start()
def send(o):
    p.stdin.write((json.dumps(o) + "\n").encode()); p.stdin.flush()
t0 = time.time()
if not hello.wait(a.wait):
    print("NO HELLO in", a.wait, "s"); p.terminate(); sys.exit(1)
print(f"hello after {time.time() - t0:.1f} s")
hm = [m for _, m in msgs if m.get("t") == "hello"][0]
print("hello:", json.dumps({k: v for k, v in hm.items() if k != "cams"}))
for c, info in hm["cams"].items():
    print(f"  cam {c}: right {info['right']} up {info['up']} size {info['size']} squares {len(info['squares'])} e2 {info['squares'].get('e2')}")
time.sleep(1.0)
st0 = [m for _, m in msgs if m.get("t") == "st"][-1]
print("status before:", json.dumps({k: st0[k] for k in ("state", "why", "workable", "tcp", "target", "h", "tip", "tilt", "yaw", "grip", "loop_ms", "q", "qc")}))
mv = [float(x) for x in a.mv.split(",")]
if a.night:
    out = Path(a.save); out.mkdir(parents=True, exist_ok=True)
    NC = {0: "overhead", 2: "wrist"}
    def counts():
        return {i: frames.get(i, [0])[0] for i in NC}
    for i, nm in NC.items():
        (out / f"day_{nm}.jpg").write_bytes(last_jpg.get(i, b""))
    c0 = counts()
    send({"t": "night", "on": True}); time.sleep(a.night)
    m_ = [m for _, m in msgs if m.get("t") == "st"][-1]
    c1 = counts()
    for i, nm in NC.items():
        (out / f"night_{nm}.jpg").write_bytes(last_jpg.get(i, b""))
    print(f"night on {a.night:.0f} s: status night={m_.get('night')} light={m_.get('light')}; saved {out}")
    for i, nm in NC.items():
        print(f"  {nm}: {c1[i] - c0[i]} frames ({(c1[i] - c0[i]) / a.night:.1f}/s), last age {frames.get(i, [0, 0, 0])[2]:.2f} s")
    send({"t": "night", "on": False}); time.sleep(4.0)
    m_ = [m for _, m in msgs if m.get("t") == "st"][-1]
    c2 = counts()
    print(f"night off: status night={m_.get('night')} light={m_.get('light')}; frames in 4 s: " + ", ".join(f"{nm} {c2[i] - c1[i]}" for i, nm in NC.items()))
n = int(a.secs * 30)
grip0 = st0["grip"]["closed"]
send({"t": "in", "mv": [0, 0, 0], "grip": grip0, "sync": True})
loopmax, refused = [0.0], [0]
def push(vec, n):
    worst = 0.0
    for i in range(n):
        send({"t": "in", "mv": vec, "yaw": 0, "tilt": 0, "grip": grip0, "slow": a.slow, "sync": True})
        time.sleep(1 / 30)
        with lock:
            sts = [m for _, m in msgs if m.get("t") == "st"]
        if sts:
            s_ = sts[-1]
            worst = max(worst, max(abs(x - y) for x, y in zip(s_["q"][:5], s_["qc"][:5])))
            loopmax[0] = max(loopmax[0], s_.get("loop_ms", 0)); refused[0] += (not s_.get("reach", True))
            if s_["state"] != "ok":
                print("  state", s_["state"], s_["why"]); break
    return worst
def standing(label, secs=2.5):
    t_end = time.time() + secs
    while time.time() < t_end:
        send({"t": "in", "mv": [0, 0, 0], "yaw": 0, "tilt": 0, "grip": grip0, "slow": a.slow, "sync": True}); time.sleep(1 / 30)
    m = [m for _, m in msgs if m.get("t") == "st"][-1]
    d = [round(x - y, 2) for x, y in zip(m["q"][:5], m["qc"][:5])]
    print(f"{label}: tcp {m['tcp']} target {m['target']}  measured - commanded (deg) {d}  correction {m.get('corr')}  light {m.get('light')}")
    return m
if a.seq:
    for seg in a.seq.split(";"):
        v, secs = seg.split(":")
        vec = [float(x) for x in v.split(",")]
        w = push(vec, int(float(secs) * 30)); time.sleep(0.8)
        m_ = [m for _, m in msgs if m.get("t") == "st"][-1]
        print(f"  {vec} for {secs} s: tcp {m_['tcp']} target {m_['target']} fingertips {m_['tip']} mm, tilt {m_['tilt']} (target {m_.get('ttilt')}), "
              f"worst |cmd - measured| {w:.1f} deg, state {m_['state']} {m_['why']}, loads {m_.get('load')}")
    standing("standing at the end")
elif a.downup:
    standing("standing at start")
    w1 = push([0, 0, -1], n); print(f"  down: worst |cmd - measured| {w1:.1f} deg"); standing("after down")
    w2 = push([0, 0, 1], n); print(f"  up  : worst |cmd - measured| {w2:.1f} deg"); standing("after up")
elif a.updown:
    w1 = push([0, 0, 1], n); time.sleep(1.0)
    mid = [m for _, m in msgs if m.get("t") == "st"][-1]
    print(f"up   : tcp {st0['tcp']} -> {mid['tcp']}  (worst |cmd - measured| {w1:.1f} deg) loads {mid.get('load')}")
    w2 = push([0, 0, -1], n); time.sleep(1.0)
    end = [m for _, m in msgs if m.get("t") == "st"][-1]
    print(f"down : tcp -> {end['tcp']}  (worst |cmd - measured| {w2:.1f} deg) loads {end.get('load')} temps {end.get('temp')}")
else:
    w = push(mv, n)
    time.sleep(0.5)
    m_ = [m for _, m in msgs if m.get("t") == "st"][-1]
    print(f"pushed {mv} for {a.secs} s: tcp {st0['tcp']} -> {m_['tcp']}, target -> {m_['target']}, tilt {st0['tilt']} -> {m_['tilt']} (target {m_.get('ttilt')}, preferred {m_.get('pref')}); "
          f"max loop {loopmax[0]:.1f} ms; status reports with 'can't reach': {refused[0]}")
time.sleep(1.0)
st1 = [m for _, m in msgs if m.get("t") == "st"][-1]
print("status after :", json.dumps({k: st1[k] for k in ("state", "why", "reach", "tcp", "target", "h", "tip", "tilt", "yaw", "grip", "loop_ms", "q", "qc", "px")}))
send({"t": "ping", "ts": 1})
time.sleep(0.5)
with lock:
    nst = sum(1 for _, m in msgs if m.get("t") == "st")
print(f"{nst} status messages in {time.time() - t0:.0f} s; frames per camera (count, bytes, last age s, sizes):",
      {i: (f[0], f[1], round(f[2], 2), f[3]) for i, f in frames.items()})
send({"t": "bye"})
try:
    p.wait(20)
except subprocess.TimeoutExpired:
    p.terminate()
print("controller exit", p.returncode)
