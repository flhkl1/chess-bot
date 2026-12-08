# 2026-12-07 (#542): moved from the session scratchpad; run from the rig checkout (chess-bot-long-arm) with ik_py.sh.
"""Run from the rig checkout. Predicted hidden droop at each square's grasp pose (TCP 20 mm over the board, vertical) from the lift compliance
fit on the ruler holds, clamped at >= 0 (never lower the verified model), fitted as setup.surface (BoardSurface Legendre order 3)."""
import json, sys
import numpy as np
import chess
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.twin import Twin
from real.boardlayout import load_model
from ik_chess.surface import BoardSurface, eval_basis, basis_terms
G_LIFT, C0 = 0.0244, -0.0042                       # rad/Nm, m (droop_fit.py on 23 ruler holds, lift >= 0)
cfg = Config.load("calib/ik_real_long.json"); tw = Twin(cfg, load_model(cfg.board_model))
board = chess.Board(None)
q0 = tw.ready_q()
rows = []
for sq in chess.SQUARE_NAMES:
    xy = np.asarray(tw.L.square_xy(sq), float)
    top = tw.L.top_at(xy)
    hov = tw.plan_hover(board, ["probe"], q0, 0.08, xy={"probe": xy})
    if not hov.ok:
        print(sq, "no hover"); continue
    qh = hov.traj[-1]
    yaw = tw.kin.tilt_yaw_deg(qh[:5])[1]
    jog = tw.plan_tcp_jog(qh, np.r_[xy, top + 0.020], tilt=0.0, yaw=yaw)
    if not jog.ok:
        jog = tw.plan_tcp_jog(qh, np.r_[xy, top + 0.020], tilt=tw.kin.tilt_yaw_deg(qh[:5])[0], yaw=yaw)
    q = jog.traj[-1][:5]
    tau = tw.sag.gravity_torque(q)
    jz = tw.sag._jac(q)[2]
    d = float(jz[1] * G_LIFT * tau[1] + C0)
    rows.append((sq, xy, max(d, 0.0), d, float(np.linalg.norm(xy - tw.kin.pan_xy))))
srf = BoardSurface.from_layout(tw.L, order=3)
XY = np.array([r[1] for r in rows]); h = np.array([r[2] for r in rows])
B = eval_basis(3, srf._uvn(XY))
nleg = sum(1 for t in basis_terms(3) if t[0] == "leg")
coef = np.zeros(B.shape[1]); coef[:nleg] = np.linalg.lstsq(B[:, :nleg], h, rcond=None)[0]
fit = B @ coef
print(f"squares {len(rows)}; droop clamped >= 0: min {h.min()*1000:.1f} max {h.max()*1000:.1f} mm; surface fit rms {np.sqrt(np.mean((fit-h)**2))*1000:.2f} mm, max {np.abs(fit-h).max()*1000:.2f}")
for rank in "12345678":
    print("rank", rank, " ".join(f"{r[0]}:{r[2]*1000:4.1f}/{f*1000:4.1f}" for r, f in zip(rows, fit) if r[0][1] == rank))
json.dump({"order": 3, "coef": [round(float(c), 6) for c in coef], "method": "droop feed-forward 2026-12-07 (#542): lift compliance 0.0244 rad/Nm + c0 -4.2 mm (23 ruler holds), predicted at each square's grasp pose, clamped >= 0, Legendre order 3"},
          open(sys.argv[1], "w"), indent=1)
print("written", sys.argv[1])
