"""Replay ONE ply of a scorecard game from its start position, with a trace of the grasp (#364). The scorecard stops at the first failed ply, so a ply past the first failure was never reached with the other settings.
python ply_diag.py PLY ARM BOARD SET OUTDIR [scorecard args...]   e.g. PLY 35 stock team27 measured out --jaw-contact stiff --mu 0.8
Adds the case 'p<PLY>' (FEN before the ply, its move) to scorecard.CASES, wraps Skills._close/_open to log: piece pose relative to the TCP before the close, the jaw angle and gap after it, contacts with the piece, the piece's motion
during the close, and (at the open) the piece's height above the board and offset from the TCP. Prints PD json lines."""
import sys, os, json, importlib.util as u
from pathlib import Path
import numpy as np, chess, mujoco
ROOT = Path(__file__).resolve().parents[3]
spec = u.spec_from_file_location("sc", ROOT / "ik_chess/scripts/scorecard.py"); sc = u.module_from_spec(spec); sys.modules["sc"] = sc
sys.path.insert(0, str(ROOT / "ik_chess/scripts")); sys.path.insert(0, str(ROOT / "ik_chess")); spec.loader.exec_module(sc)
PLY, ARM, BOARD, SET, OUT = int(sys.argv[1]), sys.argv[2], sys.argv[3], sys.argv[4], sys.argv[5]
extra = sys.argv[6:]
moves = sc.load_game("tour_k"); b = chess.Board()
for m in moves[:max(PLY - 1, 0)]: b.push(m)
mv = moves[max(PLY - 1, 0)]
if PLY > 0:
    sc.CASES[f"p{PLY}"] = [(f"tour_k ply {PLY} {b.san(mv)}", b.fen(), mv.uci())]
GAME = f"p{PLY}" if PLY > 0 else "tour_k"       # PLY 0: the whole game (pass --max-plies N to stop early); every close is logged, in game order, with the ply number
from ik_chess import motion
log = []
_close, _open = motion.Skills._close, motion.Skills._open
def pose(self):
    w = self.w; name = self.held if getattr(self, "held", None) else None
    return name
def close_w(self, g_open, rate=1.2):
    w = self.w; d, m = w.d, w.m
    rb = w.meta["robots"][self.k] if hasattr(self, "k") else w.meta["robots"][0]
    site = rb["site"]
    cand = [n for n in w.names if n in self.cl.piece_g]
    # the piece nearest the TCP
    tcp = np.array(d.site_xpos[site], float)
    name = min(cand, key=lambda n: np.linalg.norm(np.array(w.pos(n)) - tcp))
    p0 = np.array(w.pos(name), float); off0 = (p0 - tcp) * 1000
    g = _close(self, g_open, rate=rate)
    p1 = np.array(w.pos(name), float); tcp1 = np.array(d.site_xpos[site], float)
    pg = set(int(x) for x in self.cl.piece_g[name]); ag = set(int(x) for x in self.cl.arm_g.tolist())
    n = 0; pen = 0.0
    for i in range(d.ncon):
        c = d.contact[i]; g1, g2 = int(c.geom1), int(c.geom2)
        if (g1 in pg and g2 in ag) or (g2 in pg and g1 in ag): n += 1; pen = max(pen, -float(c.dist) * 1000)
    log.append(dict(ev="close", t=round(float(d.time), 1), piece=name, off_before_mm=[round(float(x), 1) for x in off0], g_hold=None if g is None else round(float(g), 3), jaw_q=round(float(self.srv.q()[5]), 3),
                    gap_mm=None if g is None else round(float(self.gap_of(g + 0.05)) * 1000, 1), n_contacts=n, pen_mm=round(pen, 2), piece_moved_in_close_mm=round(float(np.linalg.norm(p1[:2] - p0[:2]) * 1000), 1),
                    off_after_mm=[round(float(x), 1) for x in (p1 - tcp1) * 1000], tilt=round(float(w.tilt_deg(name)), 1)))
    return g
st = {}
_close_orig_log = log
def close_w2(self, g_open, rate=1.2):
    g = close_w(self, g_open, rate=rate)
    r = log[-1]; st["name"] = r["piece"]; w = self.w; rb = w.meta["robots"][self.k] if hasattr(self, "k") else w.meta["robots"][0]
    st["armed"] = True; st["site"] = rb["site"]; st["R0"] = np.array(w.d.site_xmat[rb["site"]], float).reshape(3, 3); st["up0"] = st["R0"].T @ np.array(w.d.xmat[w.bid[r["piece"]]], float).reshape(3, 3)[:, 2]
    st["off0"] = st["R0"].T @ (np.array(w.pos(r["piece"]), float) - np.array(w.d.site_xpos[rb["site"]], float)); st["p_close"] = np.array(w.pos(r["piece"]), float)
    return g
def neighbours(w, mo, name):
    pg = set(int(x) for x in mo.cl.piece_g[name]); n = 0; names = set()
    for i in range(w.d.ncon):
        c = w.d.contact[i]; g1, g2 = int(c.geom1), int(c.geom2)
        for a_, b_ in ((g1, g2), (g2, g1)):
            if a_ in pg:
                bn = w.m.body(int(w.m.geom_bodyid[b_])).name
                if bn[:2] in ("w_", "b_") and bn != name: n += 1; names.add(bn)
    return n, sorted(names)
def open_w2(self, g_open, rate=1.5):
    w = self.w; name = st.get("name")
    if name and st.get("armed") and "open_logged" not in st:
        R = np.array(w.d.site_xmat[st["site"]], float).reshape(3, 3); up = R.T @ np.array(w.d.xmat[w.bid[name]], float).reshape(3, 3)[:, 2]
        off = R.T @ (np.array(w.pos(name), float) - np.array(w.d.site_xpos[st["site"]], float))
        log.append(dict(ev="open", t=round(float(w.d.time), 1), piece=name, world_tilt=round(float(w.tilt_deg(name)), 1), pivot_in_grip_deg=round(float(np.degrees(np.arccos(np.clip(up @ st["up0"], -1, 1)))), 1),
                        slip_in_grip_mm=round(float(np.linalg.norm((off - st["off0"])[:2]) * 1000), 1), neighbour_contacts=neighbours(w, self, name), pos_open=[round(float(x), 4) for x in w.pos(name)]))
        st["p_open"] = np.array(w.pos(name), float); st["open_logged"] = True
    return _open(self, g_open, rate=rate)
_gh = motion.Skills.go_home
def gh_w(self, *a, **k):
    w = self.w; name = st.get("name")
    if name and "p_open" in st:
        log.append(dict(ev="before_retreat", piece=name, moved_since_open_mm=round(float(np.linalg.norm(np.array(w.pos(name), float)[:2] - st["p_open"][:2]) * 1000), 2), world_tilt=round(float(w.tilt_deg(name)), 1)))
    r = _gh(self, *a, **k)
    if name and "p_open" in st:
        self.srv.wait(0.3)
        log.append(dict(ev="after_retreat", piece=name, moved_since_open_mm=round(float(np.linalg.norm(np.array(w.pos(name), float)[:2] - st["p_open"][:2]) * 1000), 2), world_tilt=round(float(w.tilt_deg(name)), 1)))
        st.pop("p_open", None); st.pop("open_logged", None); st["armed"] = False
    return r
motion.Skills._close = close_w2; motion.Skills._open = open_w2; motion.Skills.go_home = gh_w
sys.argv = ["scorecard.py", "--arm", ARM, "--board", BOARD, "--set", SET, "--game", GAME, "--seed", "1", "--out", OUT, "--wrist", "team"] + extra
try:
    sc.main()
finally:
    for r in log: print("PD", json.dumps(r), flush=True)
