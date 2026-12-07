"""Touch-off sweep for the droop fit (2026-12-07, #542): Session.probe_surface at each square with the descent starting ABOVE_MM over the
expected contact (cmd_probe's 14 mm leaves rank 1, which hangs ~10 mm low, too few free-air steps for the contact rule's 6-step baseline).
Saves, per spot: the probe result (z_tcp = FK TCP at contact, from the measured joints; steps with loads). q_after is the pose AFTER\nprobe_surface's 80 mm lift: the fit recovers the contact pose by IK at (xy, z_tcp).
Run from the rig checkout:  ik_py.sh .../probe_sweep.py SQ,SQ,... OUT.json [--execute] [--above MM]"""
import json
import sys

import numpy as np

sys.path.insert(0, "ik_chess")
from real import paths  # noqa
import real.cli as C
import chess

spots, out_path = sys.argv[1].split(","), sys.argv[2]
execute = "--execute" in sys.argv
above = float(sys.argv[sys.argv.index("--above") + 1]) if "--above" in sys.argv else 30.0
cap = {}
argv = ["probe", "--config", "calib/ik_real_long.json", "--spots", spots[0], "--fen", "8/8/8/8/8/8/8/8 w - - 0 1", "--no-cameras"] + (["--execute"] if execute else [])
build_orig = C.build


def grab(a, need_arm=False):
    cap["a"] = a
    raise SystemExit(0)


C.build = grab
try:
    C.main(argv)
except SystemExit:
    pass
s = build_orig(cap["a"])
tw = s.twin
board = chess.Board(None)
out = []
try:
    if not s.at_home():
        s.open_jaw_here()
    s.snap_home(board)
    s.go_ready(board)
    s.set_jaw_here(cap["a"].jaw_deg)
    first = True
    for sq in spots:
        xy = np.asarray(tw.L.square_xy(sq), float)
        top = float(tw.from_scene(np.r_[xy, tw.L.top_at(xy)])[2])
        z_hi, z_lo = top + 0.0063, top - 0.0046
        above_sq = max(above, 45.0) if int(sq[1]) <= 3 else above     # 12-07: a1 met the board 4 mm into a 30 mm start, before the 6-step baseline
        try:
            r = s.probe_surface(board, xy, z_hi, z_lo, above_mm=above_sq, first=first)
        except Exception as ex:  # noqa: BLE001
            if "start pose is" not in str(ex):
                raise                                              # any other abort stops the sweep
            # 12-07, a1: the jaw met the board and pushed the elbow 4.3 deg off its command before the contact rule had its baseline; the
            # replayer then refused the next 1 mm step. That refusal IS the contact: the measured TCP now is the reading (pressed ~1-2 mm).
            q = s.q_now()
            zc = float(tw.tcp_of(np.median(np.array([s.q_now() for _ in range(5)]), 0)[:5])[2])
            r = {"z_tcp": round(zc, 5), "why": f"contact read at the replayer's refusal ({ex})", "pressed": True, "tilt_deg": round(float(tw.kin.tilt_yaw_deg(q[:5])[0]), 1)}
            up = tw.plan_tcp_jog(q, s.to_scene(np.r_[xy, top + 0.08]), tilt=tw.kin.tilt_yaw_deg(q[:5])[0], yaw=tw.kin.tilt_yaw_deg(q[:5])[1])
            s.execute(up, lock=q[5])                               # straight up from the MEASURED pose
        first = False
        r.update(spot=sq, above_mm=above_sq, model_top_mm=round(top * 1000, 2), q_after=[round(float(v), 5) for v in s.q_now()])
        out.append(r)
        z = r.get("z_tcp")
        s.out(f"PROBE {sq}: " + (f"contact at FK TCP {z*1000:.1f} mm = {(z - top)*1000:+.1f} mm over the model top (tip {(z - 0.0063 - top)*1000:+.1f}), tilt {r.get('tilt_deg')}"
                                 if z is not None else f"no reading ({r.get('why')})"))
        json.dump(out, open(out_path, "w"), indent=1)       # probe_surface itself lifts to 80 mm over the board after each touch
    s.finish(board)
finally:
    s.close()
