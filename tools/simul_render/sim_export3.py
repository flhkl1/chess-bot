"""Rail-aware planner export for the lean B-wood layout (PR #230 on main): one move on one board, the carriage moves along the beam by itself
(slide joint r0_rail) wherever the pick / place / clock press needs it, at the SERVO carriage speed (0.07 m/s, 0.4 m/s2).

    python sim_export3.py REPO_ROOT OUT_DIR SPEC.json

SPEC entries: {name, board (0-3 row 1, 4-7 row 2), fen, uci, housing (bool, default true)}. World poses of every visual geom per frame plus the
carriage coordinate per frame ("rail", metres from the robot's start x) are written to OUT_DIR/NAME.npz / .json (same layout as sim_export2).
One process per case."""
import json, os, sys
from pathlib import Path
import numpy as np

root = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
spec_all = json.loads(Path(sys.argv[3]).read_text())
sys.path[:0] = [str(root), str(root / "ik_chess"), str(root / "ik_chess" / "scripts")]
os.environ.setdefault("MUJOCO_GL", "egl")

import chess, mujoco
import rail_bwood
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.record import Trace
from ik_chess.world import SimWorld
from real.wrist_housing import housing_geoms

setup = json.loads((root / "calib/ik_real.json").read_text())["setup"]
WG = housing_geoms(root / "calib/wrist_hand_eye.json", setup["wrist_housing"])
J = json.loads((root / "hardware/simul_rail/layout_Bwood_lean.json").read_text())


def run(sp):
    L, bd = rail_bwood.build(J, sp["board"], None)
    b = chess.Board(sp["fen"])
    byaw = (180.0 if bd["row"] == 1 else 0.0) + (180.0 if b.turn else 0.0)
    L = L.with_(robot_white=(bool(b.turn),), yaw_deg=byaw)
    if sp.get("housing", True):
        L = L.with_(wrist_geoms=WG)
    Skills.RAIL_V, Skills.RAIL_A = 0.07, 0.4
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    w.setup(b)
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    pl = Player(w, mo, "oracle")
    pl.reset(b)
    tr = Trace(w, every=2)
    tr.attach_skills([mo])
    mo.trace = tr
    ok, why, sim_s, timeline = True, "", 0.0, []
    r = pl.play(b, chess.Move.from_uci(sp["uci"]))
    ok, why, sim_s, timeline = bool(r.ok), f"{r.phase}: {r.why}", float(r.sim_s), r.timeline
    tr.hold(10)
    print(sp["name"], "play ok" if ok else "FAILED", why[:160], "frames", len(tr.q), flush=True)
    m, d = w.m, w.d
    qadr = w.meta["robots"][0]["rail"]["qadr"]
    geoms = []
    for g in range(m.ngeom):
        if m.geom_group[g] > 2 and m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"g{g}"
        body = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.geom_bodyid[g])) or ""
        mesh = int(m.geom_dataid[g]) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH else -1
        geoms.append(dict(id=g, name=nm, body=body, type=int(m.geom_type[g]), group=int(m.geom_group[g]), size=m.geom_size[g].tolist(),
                          rgba=m.geom_rgba[g].tolist(), mesh=(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, mesh) if mesh >= 0 else None)))
    (out / "meshes").mkdir(exist_ok=True)
    for i in range(m.nmesh):
        mn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, i)
        f = out / "meshes" / f"{mn}.npz"
        if not f.exists():
            v0, nv, f0, nf = m.mesh_vertadr[i], m.mesh_vertnum[i], m.mesh_faceadr[i], m.mesh_facenum[i]
            np.savez_compressed(f, v=m.mesh_vert[v0:v0 + nv], f=m.mesh_face[f0:f0 + nf])
    ids = [g["id"] for g in geoms]
    P = np.zeros((len(tr.q), len(ids), 3), np.float32); R = np.zeros((len(tr.q), len(ids), 9), np.float32); RAIL = np.zeros(len(tr.q), np.float32)
    for k, q in enumerate(tr.q):
        d.qpos[:] = q; mujoco.mj_kinematics(m, d)
        P[k] = d.geom_xpos[ids]; R[k] = d.geom_xmat[ids]; RAIL[k] = q[qadr]
    np.savez_compressed(out / f"{sp['name']}.npz", P=P, R=R, rail=RAIL)
    sq = {chess.square_name(i): [float(v) for v in L.square_xy(chess.square_name(i))] for i in range(64)}
    json.dump(dict(spec=dict(sp, variant="BwoodLean"), ok=ok, why=why, sim_s=sim_s, frames=len(tr.q), frame_dt=sim_s / max(len(tr.q), 1), geoms=geoms, squares=sq,
                   square=float(L.square), border=float(L.border), board_thick=float(L.board_thick), board_center=list(L.center), board_yaw=float(L.yaw_deg),
                   robot=list(L.robots[0]), clock=list(L.clock_center), timeline=timeline, rail_range=[float(RAIL.min()), float(RAIL.max())]),
              open(out / f"{sp['name']}.json", "w"), default=float)


if len(spec_all) > 1 and not os.environ.get("ONE_SPEC"):
    import subprocess, tempfile
    for sp in spec_all:
        with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
            json.dump([sp], f)
        subprocess.run([sys.executable, __file__, str(root), str(out), f.name], env=dict(os.environ, ONE_SPEC="1"))
        os.unlink(f.name)
    sys.exit(0)
for sp in spec_all:
    try:
        run(sp)
    except Exception as e:
        print(sp["name"], "EXCEPTION", type(e).__name__, str(e)[:200], flush=True)
