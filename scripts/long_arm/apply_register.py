"""Write the board position the wrist camera registered (calibrate.sh register -> SESSION/loopcheck/check.json, board_from_looks)
into calib/board_model_long.json: the playing-area corners' x, y from the registration, their z (the board top, from touches) kept
from the current model, the derived fields (origin, files/ranks directions, centre, yaw) recomputed. Prints the change at every
corner and at a CHECK square (default a3) in the board's own files/ranks directions first; writes only with --write (dated backup).

  apply_register.py SESSION [--check a3] [--write]"""
import argparse
import json
import shutil
import time
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("session")
ap.add_argument("--model", default=str(Path(__file__).resolve().parents[2] / "calib/board_model_long.json"))
ap.add_argument("--check", default="a3")
ap.add_argument("--write", action="store_true")
a = ap.parse_args()
chk = json.load(open(Path(a.session) / "loopcheck/check.json"))
reg = chk.get("board_from_looks")
if not reg:
    raise SystemExit("no registration in check.json (no look found the board)")
mp = Path(a.model)
m = json.load(open(mp))
old = {k: np.array(v, float) for k, v in m["corners_mm"].items()}
new = {k: np.array([reg["corners_mm"][k][0], reg["corners_mm"][k][1], old[k][2]]) for k in ("a1", "h1", "h8", "a8")}
fd_o = (old["h1"] - old["a1"]) / np.linalg.norm(old["h1"] - old["a1"])
rd_o = (old["a8"] - old["a1"]) / np.linalg.norm(old["a8"] - old["a1"])


def centre(c, sq):
    f, r = "abcdefgh".index(sq[0]) + 0.5, int(sq[1]) - 0.5
    u = (c["h1"] - c["a1"]) / 8.0
    v = (c["a8"] - c["a1"]) / 8.0
    return c["a1"] + f * u + r * v


print(f"registration: {reg['of_looks']} looks, {reg['corners_total']} corners; centre shift {reg['shift_mm']} mm (robot x, y, z), "
      f"yaw {reg['yaw_deg']:+.2f} deg, tilt {reg['tilt_deg']:.2f} deg; runner-up {reg.get('runner_up')}")
print("each look against the consensus (mm): " + ", ".join(f"{k} {v['off_mm']}" for k, v in reg["looks"].items()))
for sq in ("a1", "h1", "h8", "a8", "d4", a.check):
    d = centre(new, sq) - centre(old, sq) if len(sq) == 2 and sq not in old else new[sq] - old[sq]
    print(f"  {sq:>3}: new - old = files {d @ fd_o:+6.1f} mm, ranks {d @ rd_o:+6.1f} mm   (robot dx {d[0]:+6.1f}, dy {d[1]:+6.1f})")
dc = centre(new, a.check) - centre(old, a.check)
print(f"CHECK {a.check}: the registration moves its centre files {dc @ fd_o:+.1f} mm, ranks {dc @ rd_o:+.1f} mm "
      f"(Andrew's ruler at a3 this morning: files ~0, ranks ~+20 toward rank 8)")
side = np.linalg.norm(new["h1"][:2] - new["a1"][:2]), np.linalg.norm(new["a8"][:2] - new["a1"][:2])
print(f"new playing area: files {side[0]:.1f} mm, ranks {side[1]:.1f} mm (8 squares of {m['square_mm']} = {8 * m['square_mm']:.0f})")
if not a.write:
    raise SystemExit(0)
bak = mp.with_name(mp.name + time.strftime(".pre_register_%Y%m%d_%H%M%S"))
shutil.copy2(mp, bak)
fd = (new["h1"] - new["a1"]) / np.linalg.norm(new["h1"] - new["a1"])
rd = (new["a8"] - new["a1"]) / np.linalg.norm(new["a8"] - new["a1"])
c = np.mean([new[k] for k in new], 0)
m["corners_mm"] = {k: v.tolist() for k, v in new.items()}
m["origin_mm"] = new["a1"].tolist()
m["files_dir"], m["ranks_dir"] = fd.tolist(), rd.tolist()
m["center_mm"] = [float(c[0]), float(c[1]), float(m["top_surface_z_mm"])]
m["yaw_deg"] = float(np.degrees(np.arctan2(fd[1], fd[0])))
m["method"] = (f"wrist-camera registration (calibrate.sh register {Path(a.session).name}: {reg['of_looks']} looks, "
               f"{reg['corners_total']} corners), x/y of the corners; z kept from the previous model. Previous: " + str(m.get("method", ""))[:300])
m.setdefault("notes", {})[f"register_{time.strftime('%Y%m%d_%H%M')}"] = {
    "session": a.session, "shift_mm": reg["shift_mm"], "yaw_deg": reg["yaw_deg"], "tilt_deg": reg["tilt_deg"],
    "looks": reg["looks"], "runner_up": reg.get("runner_up"), "backup": str(bak),
    "check_square": a.check, "check_move_files_ranks_mm": [round(float(dc @ fd_o), 1), round(float(dc @ rd_o), 1)],
    "ruler_a3_20261210": "Andrew: jaw centred left-right on a3, ~20 mm toward rank 1 (on the a3/a2 edge), bottom 88 mm over the board at a 92 mm command"}
mp.write_text(json.dumps(m, indent=1) + "\n")
print(f"WRITTEN {mp} (backup {bak})")
