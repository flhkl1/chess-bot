"""Plan one move of the long arm (ext:140,150, wrist housing from calib/) in the MuJoCo twin on a FIDE board
(57 mm squares, fide_c02, absolute piece sizes) and export the world as per-frame geom poses for Blender.

    python sim_export.py REPO_ROOT OUT_DIR NAME "FEN" uci [every]

OUT_DIR/NAME.npz holds, for every recorded frame, the world pose of every visual geom (position + rotation matrix),
plus static geom descriptions (type, mesh name, size, rgba, body, local pose) in NAME.json, and the mesh vertex/face
data of every mesh geom as OUT_DIR/meshes/<mesh>.npz. Poses are in the twin's world frame (arm pan axis at the
origin, +Y towards the board); the Blender scene places each board's frame at the rail stop.
The arm motion is the planner's real output (Skills / Player), nothing is hand keyframed.
"""
import json, os, sys
from pathlib import Path
import numpy as np

root = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
name, fen, uci = sys.argv[3], sys.argv[4], sys.argv[5]
every = int(sys.argv[6]) if len(sys.argv) > 6 else 2
sys.path[:0] = [str(root), str(root / "ik_chess")]
os.environ.setdefault("MUJOCO_GL", "egl")

import chess, mujoco
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.record import Trace
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld
from real.wrist_housing import housing_geoms

spec = json.loads((root / "calib/ik_real.json").read_text())["setup"]["wrist_housing"]
wg = housing_geoms(root / "calib/wrist_hand_eye.json", spec)
b = chess.Board(fen)
L = layout_for(0.057, "long", border=0.025, robot_white=b.turn, piece_set="fide_c02").with_(wrist_geoms=(wg if os.environ.get("NOWRIST") != "1" else ()), arm_raise=float(os.environ.get("RAISE", "0.1033")), board_thick=0.020)
w = SimWorld(L, seed=11, offset_frac=0.02, arm="long", knight_tidy=True)
w.reset_arms()
mo = Skills(w, 0)
pl = Player(w, mo, "oracle")        # oracle perception: the planner is the point of this visualisation, not the camera
pl.reset(b)
tr = Trace(w, every=every)
tr.attach_skills([mo])
mo.trace = tr
class _R: ok=True; phase=""; why=""; sim_s=0.0; timeline=[]
if uci:
    r = pl.play(b, chess.Move.from_uci(uci))
    print("play:", r.ok, r.phase, r.why, "sim_s", r.sim_s, "frames", len(tr.q), flush=True)
    tr.hold(10)
else:                                    # static board: one frame, no planning
    r = _R()
    tr.q.append(w.d.qpos.astype(np.float32).copy())

m, d = w.m, w.d
dt = float(m.opt.timestep) * every * 0 + 0.0
geoms = []
for g in range(m.ngeom):
    if m.geom_group[g] > 2 and m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
        continue
    nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"g{g}"
    body = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.geom_bodyid[g])) or ""
    mesh = int(m.geom_dataid[g]) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH else -1
    geoms.append(dict(id=g, name=nm, body=body, type=int(m.geom_type[g]), group=int(m.geom_group[g]),
                      size=m.geom_size[g].tolist(), rgba=m.geom_rgba[g].tolist(),
                      mesh=(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, mesh) if mesh >= 0 else None),
                      contype=int(m.geom_contype[g])))
(out / "meshes").mkdir(exist_ok=True)
for i in range(m.nmesh):
    mn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, i)
    v0, nv = m.mesh_vertadr[i], m.mesh_vertnum[i]
    f0, nf = m.mesh_faceadr[i], m.mesh_facenum[i]
    np.savez_compressed(out / "meshes" / f"{mn}.npz", v=m.mesh_vert[v0:v0 + nv], f=m.mesh_face[f0:f0 + nf])
ids = [g["id"] for g in geoms]
P = np.zeros((len(tr.q), len(ids), 3), np.float32)
R = np.zeros((len(tr.q), len(ids), 9), np.float32)
for k, q in enumerate(tr.q):
    d.qpos[:] = q
    mujoco.mj_kinematics(m, d)
    P[k] = d.geom_xpos[ids]
    R[k] = d.geom_xmat[ids]
np.savez_compressed(out / f"{name}.npz", P=P, R=R)
sq = {chess.square_name(i): [float(v) for v in L.square_xy(chess.square_name(i))] for i in range(64)}
json.dump(dict(squares=sq, border=float(L.border), board_thick=float(L.board_thick), arm_raise=float(L.arm_raise), geoms=geoms, frames=len(tr.q), every=every, frame_dt=float(r.sim_s) / max(len(tr.q), 1), ctrl_dt=float(m.opt.timestep), uci=uci, fen=fen,
               ok=bool(r.ok), sim_s=float(r.sim_s), layout=dict(square=L.square, center=list(L.center), yaw=L.yaw_deg),
               timeline=r.timeline), open(out / f"{name}.json", "w"), default=float)
print("saved", name, P.shape, flush=True)
