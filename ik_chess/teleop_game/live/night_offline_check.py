"""Offline check of the night view logic in robot_teleop.py: fake cameras, a temporary save file, no robot or camera needed.

    python3 night_offline_check.py      # prints PASS/FAIL per check and FAILS <n>; exits 1 on a failure
"""
import importlib.util, json, math, os, sys, types, tempfile
import shutil
from pathlib import Path
import numpy as np
LIVE = Path(__file__).resolve().parent
sys.modules["real"] = types.ModuleType("real"); sys.modules["real.paths"] = types.ModuleType("real.paths")
_chdir = os.chdir; os.chdir = lambda p: None
spec = importlib.util.spec_from_file_location("rt", LIVE / "robot_teleop.py"); rt = importlib.util.module_from_spec(spec); spec.loader.exec_module(rt)
os.chdir = _chdir
import cv2
tmp = Path(tempfile.mkdtemp()); rt.NIGHT_SAVED = tmp / "night.json"
logs = []; rt.log = lambda s: logs.append(s)

class Cap:
    def __init__(self, auto, exp, gain): self.v = {cv2.CAP_PROP_AUTO_EXPOSURE: auto, cv2.CAP_PROP_EXPOSURE: exp, cv2.CAP_PROP_GAIN: gain}; self.order = []
    def get(self, p): return self.v[p]
    def set(self, p, x): self.v[p] = x; self.order.append(p); return True
class Cam:
    def __init__(self, *a): self.cap = Cap(*a)
def own(c): return (c.cap.v[cv2.CAP_PROP_AUTO_EXPOSURE], c.cap.v[cv2.CAP_PROP_EXPOSURE], c.cap.v[cv2.CAP_PROP_GAIN])

T = rt.Teleop.__new__(rt.Teleop)
T.night_on = False; T._night_acc, T._night_q = {}, {}; T.q_cmd = np.zeros(5)
T.rig = {"wrist": Cam(3.0, 156.0, 0.0), "overhead": Cam(1.0, 156.0, 55.0), "diagonal": Cam(1.0, 152.0, 0.0)}
fails = 0
def check(name, ok):
    global fails; print(("PASS " if ok else "FAIL ") + name); fails += 0 if ok else 1

# 1. on: both night cameras saved and switched; the side camera untouched
T._set_night(True)
s = json.loads(rt.NIGHT_SAVED.read_text())
check("on: file has wrist + overhead own settings", s == {"wrist": {"auto": 3.0, "exp": 156.0, "gain": 0.0}, "overhead": {"auto": 1.0, "exp": 156.0, "gain": 55.0}})
check("on: wrist at 1 s / 255", own(T.rig["wrist"]) == (1.0, 10000.0, 255.0))
check("on: overhead at 2047 / 255", own(T.rig["overhead"]) == (1.0, 2047.0, 255.0))
check("on: side camera untouched", own(T.rig["diagonal"]) == (1.0, 152.0, 0.0) and T.rig["diagonal"].cap.order == [])
check("on: auto set before exposure (manual first)", T.rig["overhead"].cap.order[:2] == [cv2.CAP_PROP_AUTO_EXPOSURE, cv2.CAP_PROP_EXPOSURE])
# 2. on twice keeps the first (own) settings, not the night ones
T._set_night(True)
check("on twice: file still the own settings", json.loads(rt.NIGHT_SAVED.read_text())["wrist"]["exp"] == 156.0)
# 3. off: restored in order gain, exp, auto; file gone
for c in T.rig.values(): c.cap.order = []
T._set_night(False)
check("off: wrist restored", own(T.rig["wrist"]) == (3.0, 156.0, 0.0))
check("off: overhead restored", own(T.rig["overhead"]) == (1.0, 156.0, 55.0))
check("off: order gain, exp, auto", T.rig["wrist"].cap.order == [cv2.CAP_PROP_GAIN, cv2.CAP_PROP_EXPOSURE, cv2.CAP_PROP_AUTO_EXPOSURE])
check("off: file gone", not rt.NIGHT_SAVED.exists())
# 4. an older run's file (wrist only, flat) is restored to the wrist
T.rig["wrist"].cap.v.update({cv2.CAP_PROP_AUTO_EXPOSURE: 1.0, cv2.CAP_PROP_EXPOSURE: 10000.0, cv2.CAP_PROP_GAIN: 255.0})
rt.NIGHT_SAVED.write_text(json.dumps({"auto": 3.0, "exp": 156.0, "gain": 0.0}))
T._restore_night()
check("old file: wrist restored, file gone", own(T.rig["wrist"]) == (3.0, 156.0, 0.0) and not rt.NIGHT_SAVED.exists())
# 5. a camera that is not open stays in the file; switching on again keeps its entry and adds the open ones
ov = T.rig.pop("overhead")
rt.NIGHT_SAVED.write_text(json.dumps({"overhead": {"auto": 1.0, "exp": 156.0, "gain": 55.0}}))
T._restore_night()
check("missing camera: kept in the file", json.loads(rt.NIGHT_SAVED.read_text()) == {"overhead": {"auto": 1.0, "exp": 156.0, "gain": 55.0}})
T._set_night(True)
s = json.loads(rt.NIGHT_SAVED.read_text())
check("on with a leftover: both entries", set(s) == {"overhead", "wrist"} and s["wrist"]["auto"] == 3.0)
T._set_night(False); T.rig["overhead"] = ov
check("off with the overhead closed: wrist restored, overhead entry kept", own(T.rig["wrist"]) == (3.0, 156.0, 0.0) and set(json.loads(rt.NIGHT_SAVED.read_text())) == {"overhead"})
rt.NIGHT_SAVED.unlink()
# 6. the overhead's picture: a dark board pattern + noise, averaged, comes out stretched; a lit frame passes through
rng = np.random.default_rng(0)
yy, xx = np.mgrid[0:216, 0:384]
board = 3.0 + 2.0 * (((yy // 27) + (xx // 27)) % 2)                 # squares at 3 and 5 of 255
T._night_acc.clear()
for i in range(20):
    fr = np.clip(np.round(board + rng.normal(0, 2.0, board.shape)), 0, 255)
    out = T._night_picture("overhead", np.repeat(fr[..., None], 3, 2).astype(np.uint8))
acc, n = T._night_acc["overhead"]
check("overhead: running mean capped at NIGHT_STACK", n == rt.NIGHT_STACK)
a = out[..., 0].astype(float); light, darks = a[board == 5.0].mean(), a[board == 3.0].mean()
check(f"overhead: squares separate after averaging (light {light:.0f} vs dark {darks:.0f})", light - darks > 60)
one = rt.night_gray(np.repeat(np.clip(np.round(board + rng.normal(0, 2.0, board.shape)), 0, 255)[..., None], 3, 2))
o = one[..., 0].astype(float)
check(f"overhead: a single frame separates much less ({o[board == 5.0].mean() - o[board == 3.0].mean():.0f})", (o[board == 5.0].mean() - o[board == 3.0].mean()) < (light - darks))
lit = np.full((216, 384, 3), 230, np.uint8); lit[:50] = 120
check("lit frame passes through unstretched", np.array_equal(rt.night_gray(lit), lit))
out2 = T._night_picture("overhead", np.zeros((360, 640, 3), np.uint8))
check("overhead: a size change starts a new average", T._night_acc["overhead"][1] == 1 and out2.shape == (360, 640, 3))
# 7. the wrist keeps its old behaviour: blend only while still
T._night_acc.clear(); T._night_q.clear()
f1 = np.full((10, 10, 3), 40, np.uint8); f2 = np.full((10, 10, 3), 80, np.uint8)
T._night_picture("wrist", f1); T._night_picture("wrist", f2)
check("wrist: still -> 0.6 old + 0.4 new", np.allclose(T._night_acc["wrist"][0], 56.0))
T.q_cmd = np.full(5, math.radians(1.0)); T._night_picture("wrist", f1)
check("wrist: moved -> no blend", np.allclose(T._night_acc["wrist"][0], 40.0))
shutil.rmtree(tmp, ignore_errors=True)    # /tmp is RAM on these machines
print("FAILS", fails)
sys.exit(1 if fails else 0)
