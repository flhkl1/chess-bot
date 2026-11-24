"""World-frame planner export for the simul-rail visualisation (all three variants).

    python sim_export2.py REPO_ROOT OUT_DIR SPEC.json

SPEC: list of {name, variant ("R"|"B"|"Bminus"), board (index in the variant's board list), stop (index in
carriage_stops), fen, uci ("" = no move, static board)}. For each entry the twin is built IN THE LAYOUT JSON's WORLD
FRAME (metres, x/y as in hardware/simul_rail/layout_*.json, z = 0 at the table top): the robot stands at the carriage
stop (pan axis there), the board at its JSON position, the clock where the JSON puts it, long arm ext:140,150, FIDE
c02 pieces at absolute size, base 103.3 mm above the table. The arm plays the move with the project's Player/Skills
(oracle perception); per-frame world poses of all visual geoms are saved to OUT_DIR/NAME.npz / .json.
"""
import json, os, sys
from pathlib import Path
import numpy as np

root = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
spec_all = json.loads(Path(sys.argv[3]).read_text())
sys.path[:0] = [str(root), str(root / "ik_chess")]
os.environ.setdefault("MUJOCO_GL", "egl")

import chess, mujoco
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.record import Trace
from ik_chess.world import SimWorld
from real.wrist_housing import housing_geoms

FILES = {"BwoodLean": "layout_Bwood_lean.json", "Bwood": "layout_Bwood.json", "R": "layout_R_one_row.json", "B": "layout_B_two_rows.json", "Bminus": "layout_Bminus_two_rows_one_rail.json"}
PAN_AHEAD = 0.0388                       # pan axis is 38.8 mm ahead of the robot origin (geometry.Layout)
setup = json.loads((root / "calib/ik_real.json").read_text())["setup"]
WG = housing_geoms(root / "calib/wrist_hand_eye.json", setup["wrist_housing"])


def build_layout(variant, bi, si, fen):
    sys.path.insert(0, str(Path(__file__).resolve().parent)); import rigjson
    J = rigjson.load(root / "hardware/simul_rail" / FILES[variant], float(os.environ["BASE_MM"]) if os.environ.get("BASE_MM") else None)
    b = chess.Board(fen)
    mm = 0.001
    if variant.startswith("Bwood"):
        return build_bwood(J, bi, si, b)
    bd = J["boards"][bi]
    stop = J["carriage_stops"][si]
    sx, sy, syaw = stop["x"] * mm, stop["y"] * mm, stop.get("base_yaw_deg", 0.0)
    if variant == "R":
        theta = 0.0                                          # facing +Y
        cx, cy = bd["centre_x"] * mm, (bd["y_near"] + bd["y_far"]) / 2 * mm
        row2 = False
        clk = J["clocks"][bi]; cyaw = 90.0
    else:
        theta = -90.0 + syaw                                 # facing +X rotated by the base yaw
        cx, cy = bd["centre_x"] * mm, (bd["y_near"] + bd["y_far"]) / 2 * mm
        row2 = bd["row"] == 2
        clk = next(c for c in J["clocks"] if c["board"] == f"row{bd['row']}_{bd['index']}")
        cyaw = 90.0 if row2 else -90.0                       # robot end of the clock is the one nearer the seam
    fwd = np.array([-np.sin(np.deg2rad(theta)), np.cos(np.deg2rad(theta))])
    rx, ry = np.array([sx, sy]) - PAN_AHEAD * fwd
    robot_white = b.turn
    if variant == "R":
        byaw = 180.0 if robot_white else 0.0
    else:
        byaw = (0.0 if row2 else 180.0) + (180.0 if robot_white else 0.0)
    L = layout_for(0.057, "long", border=0.025, robot_white=robot_white, piece_set="fide_c02")
    L = L.with_(center=(cx, cy), yaw_deg=byaw, robots=((float(rx), float(ry), theta),), arm_raise=J["heights_z"]["base_height_above_table"] * mm, board_thick=0.020,
                wrist_geoms=WG, tray_gap=0.6, clock_center=(clk["x"] * mm, clk["y"] * mm), clock_yaw_deg=cyaw, clock_size=(clk["size_mm"][1] * mm, clk["size_mm"][0] * mm, (clk["z0"] - 737.0 + clk["size_mm"][2]) * mm), button_dx=abs(clk["robot_button_xy"][1] - clk["y"]) * mm, button_protrude=0.005)
    return L, b, J


BW_SETS = [["fide_c02", "dgt_plastic_95", "wood_war_admiral_44", "polyhaven_staunton"], ["fide_c02", "polyhaven_staunton", "dgt_plastic_95", "kripner"]]


def build_bwood(J, bi, x_mm, b):
    """B-wood: 8 different boards (square, border, thickness per board), robot on the seam at rail x = x_mm (continuous rail), base 62 mm above the table."""
    mm = 0.001
    bd = J["boards"][bi]
    row = bd["row"]
    cx, cy = bd["centre_x"] * mm, (bd["y_near"] + bd["y_far"]) / 2 * mm
    theta = -90.0 - 2.5
    fwd = np.array([-np.sin(np.deg2rad(theta)), np.cos(np.deg2rad(theta))])
    sx = (x_mm if x_mm else bd["centre_x"]) * mm
    rx, ry = np.array([sx, J.get("beam", {"y_centre": 609.6})["y_centre"] * mm]) - PAN_AHEAD * fwd
    robot_white = b.turn
    byaw = (180.0 if row == 1 else 0.0) + (180.0 if robot_white else 0.0)
    clk = next(c for c in J["clocks"] if c["board"] == f"row{row}_{bd['index']}")
    cyaw = -90.0 if row == 1 else 90.0
    pset = BW_SETS[row - 1][bd["index"]]
    L = layout_for(bd["square_mm"] * mm, "long", border=bd["border_mm"] * mm, robot_white=robot_white, piece_set=pset)
    L = L.with_(center=(cx, cy), yaw_deg=byaw, robots=((float(rx), float(ry), theta),), arm_raise=J["carriage"]["base_height_above_table_mm"] * mm,
                board_thick=bd["thickness_mm"] * mm, wrist_geoms=WG, tray_gap=0.6, clock_center=(clk["x"] * mm, clk["y"] * mm), clock_yaw_deg=cyaw,
                clock_size=(clk["size_mm"][1] * mm, clk["size_mm"][0] * mm, clk["size_mm"][2] * mm),
                button_dx=abs(clk["robot_button_xy"][1] - clk["y"]) * mm, button_protrude=0.005)
    return L, b, J


def run(sp):
    L, b, J = build_layout(sp["variant"], sp["board"], sp["stop"], sp["fen"])    # stop = stop index (R/B) or rail x in mm (Bwood, 0 = board centre)
    w = SimWorld(L, seed=11, offset_frac=0.02, arm="long", knight_tidy=True)
    w.reset_arms()
    mo = Skills(w, 0)
    pl = Player(w, mo, "oracle")
    pl.reset(b)
    tr = Trace(w, every=2)
    tr.attach_skills([mo])
    mo.trace = tr
    ok, why, sim_s, timeline = True, "", 0.0, []
    if sp["uci"]:
        r = pl.play(b, chess.Move.from_uci(sp["uci"]))
        ok, why, sim_s, timeline = bool(r.ok), f"{r.phase}: {r.why}", float(r.sim_s), r.timeline
        tr.hold(10)
    else:
        tr.q.append(w.d.qpos.astype(np.float32).copy())
    print(sp["name"], "play ok" if ok else "FAILED", why[:140], "frames", len(tr.q), flush=True)
    m, d = w.m, w.d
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
    P = np.zeros((len(tr.q), len(ids), 3), np.float32); R = np.zeros((len(tr.q), len(ids), 9), np.float32)
    for k, q in enumerate(tr.q):
        d.qpos[:] = q; mujoco.mj_kinematics(m, d)
        P[k] = d.geom_xpos[ids]; R[k] = d.geom_xmat[ids]
    np.savez_compressed(out / f"{sp['name']}.npz", P=P, R=R)
    sq = {chess.square_name(i): [float(v) for v in L.square_xy(chess.square_name(i))] for i in range(64)}
    json.dump(dict(spec=sp, ok=ok, why=why, sim_s=sim_s, frames=len(tr.q), frame_dt=sim_s / max(len(tr.q), 1), geoms=geoms, squares=sq,
                   square=float(L.square), border=float(L.border), board_thick=float(L.board_thick), board_center=list(L.center), board_yaw=float(L.yaw_deg),
                   robot=list(L.robots[0]), clock=list(L.clock_center), timeline=timeline), open(out / f"{sp['name']}.json", "w"), default=float)


if len(spec_all) > 1 and not os.environ.get("ONE_SPEC"):
    # one process per case: MuJoCo worlds are not fully freed within a process (peak RAM grew to 4 GB over 24 cases)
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
    except Exception as e:                                   # a failure is a finding: record it and go on
        print(sp["name"], "EXCEPTION", type(e).__name__, str(e)[:200], flush=True)
