"""What the JAW_MU default change does to the time law and to a carry (#364 flip PR). Prints CN json lines.
Part 1: the slip limits the time law reads from the pad friction (timelaw.slip_limits, per gripper axis close / face / tips, m/s^2), and the shear and pivot limits derived from mu (a_shear = 2 mu N / m / SAFETY, c_pivot), for each piece type at mu 0.3 and 0.8.
Part 2: the pawn e2e4 hop (main-native two-robot layout, white robot, seed 5) with the OLD default (soft jaws, mu 0.3) and the NEW default (stiff pads, mu 0.8): the carry's duration (first tick the pawn is 5 mm above the board to the open),
the peak and 95th-percentile TCP speed and acceleration along the carry (50 Hz control ticks, central differences over 3 ticks), the carry's path length, and the placement result."""
import sys, json
from pathlib import Path
import numpy as np, chess
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "ik_chess"))
from ik_chess import timelaw
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.scene import SOFT_JAW_CONTACT, STIFF_PAD_CONTACT, grip_n
from ik_chess.world import SimWorld

for typ in ("pawn", "knight", "bishop", "rook", "queen", "king"):
    row = {"part": 1, "type": typ}
    for mu in (0.3, 0.8):
        a = timelaw.slip_limits(typ, mu)
        row[f"axis_a_mu{mu}"] = None if a is None else [round(float(x), 1) for x in a]
    print("CN", json.dumps(row), flush=True)
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
for label, mu, contact in (("old default: soft jaws, mu 0.3", 0.3, SOFT_JAW_CONTACT), ("new default: stiff pads, mu 0.8", 0.8, STIFF_PAD_CONTACT)):
    w = SimWorld(L, seed=5, arm="long", offset_frac=0.0, knight_tidy=True, jaw_mu=mu, jaw_contact=contact)
    b = chess.Board(None); b.set_piece_at(chess.parse_square("e2"), chess.Piece(chess.PAWN, chess.WHITE))
    w.setup(b); w.reset_arms()
    k = L.robot_of_color(True)
    mo = Skills(w, k, log=None)
    name = next(n for n, v in w.where.items() if v == ("sq", "e2"))
    rb = w.meta["robots"][k]; site = rb["site"]; d = w.d
    rows = []; st = {}
    _open = mo._open

    def hook(srv):
        rows.append((float(d.time), float(w.pos(name)[2] - L.board_top), np.array(d.site_xpos[site], float)))

    def open_w(g, rate=1.5):
        st.setdefault("t_open", float(d.time))
        return _open(g, rate=rate)
    mo._open = open_w
    mo.srv.hooks.append(hook)
    mo.pick(name, np.asarray(w.pos(name)[:2], float))
    held = mo._held_info()
    mo.place(np.asarray(L.square_xy("e4"), float), where=("sq", "e4"))
    mo.srv.wait(0.4)
    T = np.array([r[0] for r in rows]); Z = np.array([r[1] for r in rows]); P = np.array([r[2] for r in rows])
    i0 = int(np.argmax(Z > 0.005)); i1 = int(np.searchsorted(T, st["t_open"]))
    dt = np.median(np.diff(T)); Pc = P[i0:i1]; Tc = T[i0:i1]
    v = (Pc[2:] - Pc[:-2]) / (Tc[2:] - Tc[:-2])[:, None]
    acc = (Pc[2:] - 2 * Pc[1:-1] + Pc[:-2]) / dt ** 2
    sp = np.linalg.norm(v, axis=1); ac = np.linalg.norm(acc, axis=1)
    out = dict(part=2, config=label, jaw_mu=mu, held_axis_a_close_face_tips=[round(float(x), 1) for x in held.axis_a], a_shear=round(float(held.a_shear), 1), c_pivot=round(float(held.c_pivot), 5), a_tip=round(float(held.a_tip), 1),
               pawn_mass_g=round(float(held.mass) * 1000, 2), grip_n=grip_n(), control_dt_s=round(float(dt), 4),
               carry_duration_s=round(float(Tc[-1] - Tc[0]), 2), path_length_mm=round(float(np.sum(np.linalg.norm(np.diff(Pc, axis=0), axis=1)) * 1000), 1),
               tcp_speed_peak_mm_s=round(float(sp.max() * 1000), 1), tcp_speed_p95_mm_s=round(float(np.percentile(sp, 95) * 1000), 1),
               tcp_acc_peak_m_s2=round(float(ac.max()), 2), tcp_acc_p95_m_s2=round(float(np.percentile(ac, 95)), 2))
    print("CN", json.dumps(out), flush=True)
    del mo, w
