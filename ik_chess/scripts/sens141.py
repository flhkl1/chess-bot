"""#141: inverse-dynamics SENSITIVITY of the departure torque to the gripper hardware. For each case (the simul-rail R / stop 0 first moves at the 103.3 mm base, ik_chess/tests/data/departure_cases_R.json, plus e2e4 / e4d5
from the start position) the planner's commanded stream is recorded with the tracking monitor OFF (so the whole plan is captured even where the sim would freeze), then arm.TorqueModel (mj_inverse: gravity, inertia, damping, the
shoulder spring) is evaluated on edited copies of the model:  peak |tau| per joint as a percentage of the 2.94 N m stall.
Variants: baseline (the sim as built: the camera, bracket and housing carry NO mass: density 0, scene.py);  +camera (a point mass at the hand-eye camera centre (3, 49, -68) mm in the gripper frame, CAM_G grams: the real arm);
(a) the whole end effector (gripper model + camera) scaled to 50 / 75 %;  (b) the camera mass moved onto the roll axis (same z);  (c) the gripper moved d = 20 / 30 mm toward the wrist along the roll axis (an upper bound on a shorter
gripper: the TCP would also move, so the same joint path reaches a different point);  (d) the shoulder spring stiffness x0 / 0.5 / 1.5.
    python sens141.py OUT.json [--cases all|names] [--raise-mm 103.3] [--cam-g 35] [--one NAME]"""
import argparse, json, os, subprocess, sys, time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "src"), str(Path(__file__).resolve().parent)]
os.environ.setdefault("MUJOCO_GL", "osmesa")
CAM_POS = (0.003, 0.049, -0.068)       # hand-eye camera centre in the gripper frame (calib/wrist_hand_eye.json, ik_chess/real/wrist_housing.py)
START = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1"
AFTER_E4_D5 = "rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2"


def add_point_mass(m, b, mass, p):
    """Add a point mass `mass` at p (body frame b) to the body's explicit inertial: new COM, full inertia (parallel axis), re-diagonalised."""
    import numpy as np, mujoco
    M0, c0 = float(m.body_mass[b]), m.body_ipos[b].copy()
    R = np.zeros(9); mujoco.mju_quat2Mat(R, m.body_iquat[b]); R = R.reshape(3, 3)
    I0 = R @ np.diag(m.body_inertia[b]) @ R.T
    M1 = M0 + mass
    c1 = (M0 * c0 + mass * np.asarray(p)) / M1
    def pa(M, d): return M * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    I1 = I0 + pa(M0, c0 - c1) + pa(mass, np.asarray(p) - c1)
    w, V = np.linalg.eigh(I1)
    if np.linalg.det(V) < 0:
        V[:, 2] *= -1
    q = np.zeros(4); mujoco.mju_mat2Quat(q, V.flatten())
    m.body_mass[b], m.body_ipos[b], m.body_inertia[b], m.body_iquat[b] = M1, c1, w, q


def subtree(m, b):
    out = [b]
    for i in range(m.nbody):
        j = i
        while j > 0:
            if m.body_parentid[j] == b and i != b:
                out.append(i); break
            j = m.body_parentid[j]
    return sorted(set(out))


def variants(tm, cam_g):
    """-> {name: callable(copy of TorqueModel) -> None} applied on a fresh TorqueModel each; also returns the gripper body info."""
    import numpy as np, mujoco
    gb = tm.rb["gbody"]
    cam = cam_g / 1000.0
    def base_real(t): add_point_mass(t.m, t.rb["gbody"], cam, CAM_POS)
    def scale_ee(s, with_cam=True):
        def f(t):
            if with_cam: add_point_mass(t.m, t.rb["gbody"], cam, CAM_POS)
            for b in subtree(t.m, t.rb["gbody"]):
                t.m.body_mass[b] *= s; t.m.body_inertia[b] *= s
        return f
    def cam_on_axis(t): add_point_mass(t.m, t.rb["gbody"], cam, (0.0, 0.0, CAM_POS[2]))
    def shorten(d):
        def f(t):
            add_point_mass(t.m, t.rb["gbody"], cam, CAM_POS)
            R = np.zeros(9); mujoco.mju_quat2Mat(R, t.m.body_quat[t.rb["gbody"]]); R = R.reshape(3, 3)
            t.m.body_pos[t.rb["gbody"]] += R @ np.array([0.0, 0.0, d])        # toward the wrist: +z of the gripper frame (the TCP is at z = -98 mm)
        return f
    def spring(k):
        def f(t):
            add_point_mass(t.m, t.rb["gbody"], cam, CAM_POS)
            t.m.tendon_stiffness[:] *= k
        return f
    v = {"baseline (sim as built, no camera mass)": lambda t: None, f"+camera {cam_g:g} g off-axis (real)": base_real,
         "(a) EE x0.75 (gripper + camera)": scale_ee(0.75), "(a) EE x0.50 (gripper + camera)": scale_ee(0.5),
         "(b) camera on the roll axis": cam_on_axis, "(c) gripper 20 mm toward the wrist": shorten(0.020), "(c) gripper 30 mm toward the wrist": shorten(0.030),
         "(d) spring x0": spring(0.0), "(d) spring x0.5": spring(0.5), "(d) spring x1.5": spring(1.5)}
    return v


def run_one(name, fen, uci, raise_mm, cam_g):
    import numpy as np, chess
    import ik_chess.arm as A
    import departure_sweep as D
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.world import SimWorld
    L, b = D.build(fen, raise_mm)
    w = SimWorld(L, seed=11, offset_frac=0.02, arm="long", knight_tidy=True)
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    pl = Player(w, mo, "oracle")
    pl.reset(b)
    rows = []
    A.Servo._monitor = lambda self, q6, clear=None: None                    # capture the whole plan, whatever the sim would do
    orig = A.Servo.tick
    def tick(self, q6):
        rows.append(np.asarray(q6, float).copy())
        return orig(self, q6)
    A.Servo.tick = tick
    try:
        pl.play(b, chess.Move.from_uci(uci))
    except Exception:           # noqa: BLE001
        pass
    q = np.array(rows)[:, :5]
    if len(q) < 10:
        return dict(name=name, error="no stream")
    dt = float(w.srv.dt)
    t = np.arange(len(q)) * dt
    # first 4 s (the departure that failed) and the whole stream
    out = dict(name=name, ticks=len(q), dt=dt)
    stall = A.STALL
    base_tm = A.TorqueModel(w.m, w.meta, 0)
    for vn, fn in variants(base_tm, cam_g).items():
        tm = A.TorqueModel(w.m, w.meta, 0)
        fn(tm)
        mujoco_set = __import__("mujoco").mj_setConst
        mujoco_set(tm.m, tm.d)
        prof = np.abs(tm.profile(t, q))
        grav = np.abs(np.array([tm.tau(x, np.zeros(5), np.zeros(5)) for x in q[::4]]))
        k4 = int(4.0 / dt)
        out[vn] = dict(peak_pct_all=(100 * prof.max(0) / stall).round(1).tolist(), peak_pct_first4s=(100 * prof[:k4].max(0) / stall).round(1).tolist(), static_peak_pct=(100 * grav.max(0) / stall).round(1).tolist())
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out"); ap.add_argument("--cases", default="all"); ap.add_argument("--raise-mm", type=float, default=103.3); ap.add_argument("--cam-g", type=float, default=35.0); ap.add_argument("--one", default="")
    a = ap.parse_args()
    spec = json.loads((ROOT / "ik_chess/tests/data/departure_cases_R.json").read_text())
    allc = {s["name"]: (s["fen"], s["uci"]) for s in spec}
    allc["e2e4"] = (START, "e2e4"); allc["e4d5"] = (AFTER_E4_D5, "e4d5")
    if a.one:
        fen, uci = allc[a.one]
        print("ROW " + json.dumps(run_one(a.one, fen, uci, a.raise_mm, a.cam_g), default=float), flush=True)
        return
    names = list(allc) if a.cases == "all" else a.cases.split(",")
    rows = []
    for n in names:
        p = subprocess.run([sys.executable, __file__, a.out, "--raise-mm", str(a.raise_mm), "--cam-g", str(a.cam_g), "--one", n], capture_output=True, text=True)
        line = next((l for l in p.stdout.splitlines() if l.startswith("ROW ")), None)
        rows.append(json.loads(line[4:]) if line else dict(name=n, error=p.stderr[-300:]))
        print(n, "done" if line else "FAILED " + p.stderr[-200:], flush=True)
    Path(a.out).write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main()
