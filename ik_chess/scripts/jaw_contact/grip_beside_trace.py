"""Is 'holding' true when the jaw closes 6 or 9 mm beside the pawn? (#364 flip; tests/test_grip_check_sim.py::test_a_jaw_closing_beside_the_pawn_is_never_reported_holding fails on the flip.)
The test's world and aim (kripner pawn, long arm, pick aimed OFF mm along x from the pawn). For each aim and each variant (scene default = stiff pads + mu 0.8; old soft jaw at mu 0.8; main's old default soft jaw at mu 0.3) prints GB json:
the pawn's offset from the TCP in the gripper frame before and after the close, the pawn's displacement during the close, the jaw angle and gap at the stall against the pawn's width, the pad contacts at the end of the close (count, normal force on the piece from the moving and the fixed jaw, the contact points along the
jaw axis), the grip check's verdict (+ its load / stall values), whether the pick raised Fail, mo.held, and what the pawn did after the pick (height above the board, tilt, xy shift from where it stood)."""
import sys, os, json
from pathlib import Path
import numpy as np, mujoco
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "ik_chess/tests"))
import test_grip_check_sim as T
from ik_chess import scene
from ik_chess.motion import Fail

def run(label, off):
    w, mo, name = T._world()
    d, m = w.d, w.m
    rb = w.meta["robots"][0]; site = rb["site"]
    pg = set(int(g) for g in mo.cl.piece_g[name]); ag = set(int(g) for g in mo.cl.arm_g.tolist())
    p_start = np.array(w.pos(name), float); st = {}
    _close = mo._close
    def frame():
        R = np.array(d.site_xmat[site], float).reshape(3, 3); return R
    def off_g(): return (frame().T @ (np.array(w.pos(name), float) - np.array(d.site_xpos[site], float))) * 1000
    def close_w(g_open, rate=1.2):
        st["off_before"] = off_g(); st["p0"] = np.array(w.pos(name), float)
        g = _close(g_open, rate=rate)
        R = frame(); f6 = np.zeros(6); F = {"moving": 0.0, "fixed": 0.0}; pts = []
        for i in range(d.ncon):
            c = d.contact[i]; g1, g2 = int(c.geom1), int(c.geom2)
            if (g1 in pg and g2 in ag) or (g2 in pg and g1 in ag):
                o = g2 if g1 in pg else g1; mujoco.mj_contactForce(m, d, i, f6)
                nm = m.body(int(m.geom_bodyid[o])).name; k = "moving" if "moving_jaw" in nm else "fixed"
                F[k] += abs(float(f6[0])); pts.append((k, [round(float(x), 1) for x in (R.T @ (np.array(c.pos, float) - np.array(w.pos(name), float)) * 1000)]))
        st.update(g_hold=None if g is None else float(g), jaw_q=float(mo.srv.q()[5]), F=F, n=len(pts), pts=pts[:6], off_after=off_g(), shove=float(np.linalg.norm(np.array(w.pos(name), float)[:2] - st["p0"][:2]) * 1000),
                  gap=None if g is None else float(mo.gap_of(g + 0.05)) * 1000)
        return g
    mo._close = close_w
    fail = None
    try:
        mo.pick(name, w.pos(name)[:2] + np.array([off, 0.0]))
    except Fail as e:
        fail = f"{e.phase}: {e.why}"[:120]
    ev = [e for e in mo.grip_events if e["event"] == "grip_close"]
    p = np.array(w.pos(name), float)
    out = dict(variant=label, aim_off_mm=off * 1000, fail=fail, held=mo.held, verdicts=[(e["verdict"], {k: e[k] for k in e if k in ("stall", "lead", "cmd", "load_pct")}) for e in ev],
               off_before_close_mm=[round(float(x), 1) for x in st.get("off_before", [])], off_after_close_mm=[round(float(x), 1) for x in st.get("off_after", [])], shove_in_close_mm=round(st.get("shove", -1), 1),
               jaw_q=round(st.get("jaw_q", 0), 3), gap_at_stall_mm=None if st.get("gap") is None else round(st["gap"], 1), pawn_width_mm=round(2 * mo.spec(name)[2] * 1000, 1),
               pad_contacts=dict(n=st.get("n"), force_N=st.get("F"), points_in_gripper_frame_mm=st.get("pts")),
               after_pick=dict(height_above_board_mm=round(float((p[2] - w.L.board_top) * 1000), 1), tilt_deg=round(float(w.tilt_deg(name)), 1), xy_shift_from_start_mm=round(float(np.linalg.norm(p[:2] - p_start[:2]) * 1000), 1)))
    print("GB", json.dumps(out), flush=True)

for label, contact, mu in (("scene default: stiff pads, mu 0.8", None, "0.8"), ("old soft jaw, mu 0.8", scene.SOFT_JAW_CONTACT, "0.8"), ("main's old default: soft jaw, mu 0.3", scene.SOFT_JAW_CONTACT, "0.3")):
    if contact is not None:
        scene.JAW_CONTACT = contact
    os.environ["IK_JAW_MU"] = mu
    for off in (0.0, 0.006, 0.009):
        run(label, off)
