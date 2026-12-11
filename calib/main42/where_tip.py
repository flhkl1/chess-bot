"""Where the fixed jaw's tip REALLY was at each grip of a run, by the touch-calibrated arm model (kin_fit.json: joint offsets + swivel play,
board pose re-solved): board coordinates, offset from the target square's centre, height over the board."""
import sys, json, numpy as np
exec(open("calib/main42/fit_kin.py").read().split("p0_ = np.zeros(4)")[0])
k = json.load(open("calib/main42/kin_fit.json")); par = np.r_[k["joint_offsets_rad"][1:4], k["pan_play_rad"]]
T = tips(par); Rb, tb = kabsch(T)
R0, t0 = kabsch(tips(np.zeros(4)))
run = sys.argv[1]; sq = sys.argv[2] if len(sys.argv) > 2 else "e5"
f, r = "abcdefgh".index(sq[0]), int(sq[1]) - 1
rows = [json.loads(l) for l in open(run + "/joints.jsonl")]
def true_tip(q, s):
    qq = np.array(q[:5], float) + np.r_[0, par[:3], 0]; qq[0] += par[3] * s
    p, Rm = body(qq); X = tw.from_scene(p + Rm @ c_body) * 1000.0
    return (X - tb) @ Rb                                   # board coordinates (mm), z = height over the touched surface
prev = None
for i, rw in enumerate(rows):
    if rw["phase"] == "close" and (prev is None or rows[i - 1]["phase"] != "close"):
        j = i - 1
        dirn = np.sign(rows[j]["meas"][0] - rows[max(0, j - 40)]["meas"][0]) or 1.0
        pb = true_tip(rw["meas"], -dirn)                   # pan decreasing = walking a->h (+1 in the touch convention)
        pc, Rm = body(np.array(rw["cmd"][:5], float)); plan = ((tw.from_scene(pc + Rm @ c_body) * 1000.0) - t0) @ R0
        print(f"   planned fixed-jaw tip: {sq} centre {plan[0] - (f + .5) * SQ:+.1f} along files, {plan[1] - (r + .5) * SQ:+.1f} along ranks, "
              f"{plan[2]:+.1f} mm over the board -> the arm's error at the grip: files {pb[0] - plan[0]:+.1f}, ranks {pb[1] - plan[1]:+.1f}, height {pb[2] - plan[2]:+.1f} mm")
        print(f"t {rw['t']:.1f}: fixed-jaw tip at board ({pb[0]:.1f}, {pb[1]:.1f}) mm = {sq} centre {pb[0] - (f + .5) * SQ:+.1f} along files, "
              f"{pb[1] - (r + .5) * SQ:+.1f} along ranks; tip {pb[2]:+.1f} mm over the board (pan moving {'down' if dirn < 0 else 'up'})")
    prev = rw
