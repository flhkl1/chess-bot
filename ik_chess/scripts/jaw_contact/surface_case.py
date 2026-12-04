"""One case of tests/test_surface_executed.py with per-phase numbers (#377, #364). python surface_case.py KIND UCI [aware=1]; contact/friction from the env knobs (IK_JAW_MU, IK_JAW_SOLIMP). Uses the test's own _play (seed 4).
Wraps Skills._close/_open/go_home: at the close the held piece's offset from the TCP (gripper frame, mm), its shove during the close, contacts and penetration; at the open its slip in the grip since the close (carry drift), pivot, world tilt,
neighbour contacts; then the movement of the piece between the open and the start of the retreat (kick) and during the retreat. Prints SC json lines and the test's own result dict."""
import sys, os, json
from pathlib import Path
import numpy as np, mujoco
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "ik_chess/tests"))
import test_surface_executed as T
from ik_chess import motion
KIND, UCI = sys.argv[1], sys.argv[2]; AWARE = (sys.argv[3] != "0") if len(sys.argv) > 3 else True
ev = []; st = {}
_close, _open, _gh = motion.Skills._close, motion.Skills._open, motion.Skills.go_home
def frame(self):
    w = self.w; rb = w.meta["robots"][self.k if hasattr(self, "k") else 0]
    return rb["site"], np.array(w.d.site_xmat[rb["site"]], float).reshape(3, 3)
def close_w(self, g_open, rate=1.2):
    w = self.w; d = w.d; site, R = frame(self); tcp = np.array(d.site_xpos[site], float)
    name = min([n for n in w.names if n in self.cl.piece_g], key=lambda n: np.linalg.norm(np.array(w.pos(n)) - tcp))
    p0 = np.array(w.pos(name), float); off0 = R.T @ (p0 - tcp)
    g = _close(self, g_open, rate=rate)
    site, R1 = frame(self); p1 = np.array(w.pos(name), float); tcp1 = np.array(d.site_xpos[site], float)
    pg = set(int(x) for x in self.cl.piece_g[name]); ag = set(int(x) for x in self.cl.arm_g.tolist()); n = 0; pen = 0.0
    for i in range(d.ncon):
        c = d.contact[i]; a, b = int(c.geom1), int(c.geom2)
        if (a in pg and b in ag) or (b in pg and a in ag): n += 1; pen = max(pen, -float(c.dist) * 1000)
    st.update(name=name, armed=True, R0=R1, up0=R1.T @ np.array(d.xmat[w.bid[name]], float).reshape(3, 3)[:, 2], off1=R1.T @ (p1 - tcp1))
    ev.append(dict(ev="close", piece=name, offset_before_close_mm=[round(float(x) * 1000, 1) for x in off0], shove_in_close_mm=round(float(np.linalg.norm(p1[:2] - p0[:2]) * 1000), 1), g_hold=None if g is None else round(float(g), 3),
                   n_contacts=n, pen_mm=round(pen, 2), world_tilt=round(float(w.tilt_deg(name)), 1)))
    return g
def open_w(self, g_open, rate=1.5):
    w = self.w; name = st.get("name")
    if name and st.get("armed") and "po" not in st:
        site, R = frame(self); d = w.d; tcp = np.array(d.site_xpos[site], float); off = R.T @ (np.array(w.pos(name), float) - tcp)
        up = R.T @ np.array(d.xmat[w.bid[name]], float).reshape(3, 3)[:, 2]
        st["po"] = np.array(w.pos(name), float)
        ev.append(dict(ev="open", carry_slip_in_grip_mm=round(float(np.linalg.norm((off - st["off1"])[:2]) * 1000), 1), pivot_deg=round(float(np.degrees(np.arccos(np.clip(up @ st["up0"], -1, 1)))), 1), world_tilt=round(float(w.tilt_deg(name)), 1)))
    return _open(self, g_open, rate=rate)
def gh_w(self, *a, **k):
    w = self.w; name = st.get("name")
    if name and "po" in st:
        ev.append(dict(ev="kick_before_retreat_mm", v=round(float(np.linalg.norm(np.array(w.pos(name), float)[:2] - st["po"][:2]) * 1000), 2)))
        p_b = np.array(w.pos(name), float)
    r = _gh(self, *a, **k)
    if name and "po" in st:
        self.srv.wait(0.3); ev.append(dict(ev="retreat_move_mm", v=round(float(np.linalg.norm(np.array(w.pos(name), float)[:2] - p_b[:2]) * 1000), 2)))
        st.pop("po", None); st["armed"] = False
    return r
motion.Skills._close, motion.Skills._open, motion.Skills.go_home = close_w, open_w, gh_w
res, w, mos = T._play(KIND, UCI, aware=AWARE)
for e in ev: print("SC", json.dumps(e), flush=True)
print("SC", json.dumps(dict(ev="result", mu=os.environ.get("IK_JAW_MU", "0.3"), stiff=bool(os.environ.get("IK_JAW_SOLIMP")), kind=KIND, uci=UCI, ok=res["ok"], why=res["why"], err_mm=round(res["err_mm"], 3), dz_mm=round(res["dz_mm"], 2), tilt=round(res["tilt"], 1), lost=res["lost_events"], below=res["below"], touches=res["touches"])), flush=True)
