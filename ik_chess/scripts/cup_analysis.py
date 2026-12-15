"""Hand-over cup on the B-wood carriage (ANALYSIS; PR #315, docs/SIMUL_RAIL.md "Graveyard (#324)"). One or two cups (60 mm outer, walls 3 mm x 12 mm, floor 10 mm above the carriage plate top) ON THE CARRIAGE PLATE in front of the arm, in line.
 1. REACH  : which cup positions (arm-frame a = along the rail ahead of the pan axis, b = across, plate 110 mm wide, 252 mm ahead of the axis) the long arm can drop a pawn AND a queen into at <= 15 deg (kinematic; independent of the station,
             because cup and arm ride together).
 2. CLEARANCE (real geometry): the cups are boxes in the MuJoCo model; mj_geomDistance from every collidable arm geom to every cup box (a) at the stock forward rest pose (LONG_REST_Q of branch rest-pose-stock), (b) along a planned
             board-to-cup move: lift to carry height over the square, straight line over the cup, descend into the cup (jaws open), ascend, joint-space return to the rest pose; IK-continued Cartesian waypoints every 10 mm.
 3. CAMERA : the wrist camera at the rest pose: render with the cups empty and with a queen in the first cup; is the cup centre in the frustum and visible.
Usage: python scripts/cup_analysis.py OUTDIR [BOARD]"""
import sys, json, gc, importlib.util as u
from pathlib import Path
import numpy as np
import mujoco
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("gd", ROOT + "/ik_chess/scripts/graveyard_design.py"); G = u.module_from_spec(sp); sp.loader.exec_module(G)
R = G.R
from ik_chess.motion import Skills
from ik_chess.reach import SEEDS
from ik_chess.world import SimWorld
out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
bi = int(sys.argv[2]) if len(sys.argv) > 2 else 3
DX = -0.170
LONG_REST_Q = np.array([0.0, -0.9077, 1.4500, -1.5707, -1.2, 0.3])        # branch rest-pose-stock, arm.py: pan 0, lift 52 deg back, elbow 83, wrist -90, roll -1.2
OUT, WALL, WH, FLOOR, PITCH = 0.060, 0.003, 0.012, 0.010, 0.064             # cup outer side, wall thickness, wall height above the floor, floor above the plate, cup-to-cup pitch (in line)
TILTS = (0.0, 5.0, -5.0, 10.0, -10.0, 15.0, -15.0)


def ik(kin, p, yaw, tilt, seeds):
    for sd in seeds:
        q, e, te, he = kin.solve(p, yaw, tilt, sd, iters=60)
        if e < 1e-3 and te < 2.0 and abs(he) < 0.05:
            return q
    return None


def reach_ok(kin, p):
    for t in TILTS:
        for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
            if ik(kin, p, yaw, t, SEEDS) is not None:
                return True
    return False


def cup_boxes(cx, cy, z_plate):
    """Static boxes ('box', x, y, z_bottom, hx, hy, height) for one cup centred at world (cx, cy): floor + 4 walls."""
    z0 = z_plate
    h = OUT / 2
    bx = [("box", cx, cy, z0, h, h, FLOOR)]
    zw = z0 + FLOOR
    bx += [("box", cx - h + WALL / 2, cy, zw, WALL / 2, h, WH), ("box", cx + h - WALL / 2, cy, zw, WALL / 2, h, WH),
           ("box", cx, cy - h + WALL / 2, zw, h, WALL / 2, WH), ("box", cx, cy + h - WALL / 2, zw, h, WALL / 2, WH)]
    return bx


# ---------------------------------------------------------------- 1. reach (world 1)
L0, bd = R.rb.build(R.J, bi, None)
w = SimWorld(L0, seed=7, arm="ext:140,150", offset_frac=0.0)
mo = Skills(w, 0, log=None); kin = w.kins[0]
pan = np.asarray(mo.kin.pan_xy).copy(); plate_z = float(L0.arm_raise)
gh = {t: mo.spec(n)[1] for t, n in (("pawn", next(n for n in w.names if "_P_" in n)), ("queen", next(n for n in w.names if "_Q_" in n)))}
print("CUP setup", json.dumps(dict(board=bi, pan_mm=[round(float(x) * 1000, 1) for x in pan], plate_top_mm=round(plate_z * 1000, 1), grasp_h_mm={k: round(v * 1000, 1) for k, v in gh.items()})), flush=True)
cells = {}
for a in range(60, 221, 10):
    for b in (-30, -20, -10, 0, 10, 20, 30):
        p = lambda t_: [pan[0] + a / 1000.0, pan[1] + b / 1000.0, plate_z + FLOOR + gh[t_] + 0.0008]
        cells[(a, b)] = reach_ok(kin, p("pawn")) and reach_ok(kin, p("queen"))
reachable = sorted(k for k, v in cells.items() if v)
print("CUP reach", json.dumps(dict(cells_a_b_mm_reachable=reachable, n=len(reachable), n_total=len(cells))), flush=True)
arrs = [(a, b) for (a, b) in reachable if cells.get((a + 60, b)) or cells.get((a + 70, b))]       # 2 in-line cups: the second centre is a + 64: use the nearest tested cell (a + 60 or a + 70) as the proxy, re-checked exactly below
arrs = [(a, b) for (a, b) in reachable if a + 64 <= 217 and b in (-20, 0, 20) and a % 20 == 0]
exact = []
for (a, b) in arrs:
    p2 = lambda t_: [pan[0] + (a + PITCH) / 1000.0, pan[1] + b / 1000.0, plate_z + FLOOR + gh[t_] + 0.0008]
    if reach_ok(kin, p2("pawn")) and reach_ok(kin, p2("queen")):
        exact.append((a, b))
print("CUP two_cup_arrangements", json.dumps(dict(a_b_mm=exact)), flush=True)
sq_targets = []
hh = [L0.piece_height("pawn")]
squares = ["a1", "h1", "a8", "h8", "e4", "d5", "a4", "h4", "d1", "e8", "b3", "g6"]
sq_xy = {s: np.asarray(L0.square_xy(s), float) - np.array([DX, 0.0]) for s in squares}           # kin frame (arm at the board's centre station); the real station shifts the arm by DX
board_top = float(L0.board_top)
del w, mo, kin
gc.collect()

# ---------------------------------------------------------------- 2. clearance (world 2: cups as static boxes)
stat = []
tags = []
for (a, b) in exact:
    for k in range(2):
        cx, cy = pan[0] + (a + k * PITCH) / 1000.0, pan[1] + b / 1000.0
        i0 = len(stat); stat += cup_boxes(cx, cy, plate_z); tags.append((a, b, k, i0, len(stat)))
L1 = L0.with_(extra_statics=tuple(L0.extra_statics) + tuple(stat))
nbase = len(L0.extra_statics)
w = SimWorld(L1, seed=7, arm="ext:140,150", offset_frac=0.0)
mo = Skills(w, 0, log=None); kin = w.kins[0]
m, d = w.m, w.d
rbm = w.meta["robots"][0]
arm_g = []
for g in range(m.ngeom):
    b_ = m.geom_bodyid[g]
    n_ = m.body(b_).name
    if (n_.startswith("r0_") or n_.startswith("r0")) and n_ != "base" and not n_.endswith("base") and (m.geom_contype[g] or m.geom_conaffinity[g]):
        arm_g.append(g)
print("CUP arm geoms", len(arm_g), sorted(set(m.body(m.geom_bodyid[g]).name for g in arm_g)), flush=True)
xs_g = {i: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"xs{nbase + i}") for i in range(len(stat))}
fromto = np.zeros(6)


def set_q(q5, grip):
    for ad, v in zip(rbm["qadr"][:5], q5[:5]):
        d.qpos[ad] = v
    d.qpos[rbm["qadr"][5]] = grip
    mujoco.mj_forward(m, d)


def min_dist(geoms_cup):
    best = 1e9
    for gc_ in geoms_cup:
        for ga in arm_g:
            dd = mujoco.mj_geomDistance(m, d, ga, gc_, 0.06, fromto)
            if dd < best:
                best = dd
    return best


def cup_geoms(a, b):
    return [xs_g[i] for (aa, bb, k, i0, i1) in tags if (aa, bb) == (a, b) for i in range(i0, i1)]


grip_open = float(mo.g_for_gap(0.024))
rest = {}
for (a, b) in exact:
    set_q(LONG_REST_Q[:5], LONG_REST_Q[5])
    rest[(a, b)] = min_dist(cup_geoms(a, b))
print("CUP rest_clearance_mm", json.dumps({f"a{a}_b{b}": round(v * 1000, 1) for (a, b), v in rest.items()}), flush=True)


def path_check(a, b, sq, z_carry, step=0.010):
    """Min arm-to-cup distance (m) along: over the square at z_carry -> over the cup -> down into the cup -> up -> joint return to rest. None if IK breaks on the way."""
    cupc = np.array([pan[0] + (a + 0.5 * PITCH) / 1000.0, pan[1] + b / 1000.0])       # aim at the cup pair centre for the transit; the drop is into cup 0 (the first slot)
    c0 = np.array([pan[0] + a / 1000.0, pan[1] + b / 1000.0])
    z_cup = plate_z + FLOOR + gh["pawn"] + 0.0008
    pts = []
    A = np.r_[sq_xy[sq], z_carry]; B = np.r_[c0, z_carry]; C = np.r_[c0, z_cup]
    for P0, P1 in ((A, B), (B, C), (C, B)):
        n = max(2, int(np.linalg.norm(P1 - P0) / step))
        pts += [P0 + (P1 - P0) * i / n for i in range(n + 1)]
    cups = cup_geoms(a, b)
    best, q_prev, yaw0, t0 = 1e9, None, None, None
    for idx, p in enumerate(pts):
        q = None
        if q_prev is None:
            for t in TILTS:
                for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
                    q = ik(kin, p, yaw, t, SEEDS)
                    if q is not None:
                        yaw0, t0 = yaw, t; break
                if q is not None:
                    break
        else:
            for t in (t0,) + tuple(x for x in TILTS if x != t0):
                q = ik(kin, p, yaw0, t, [q_prev])
                if q is not None:
                    t0 = t; break
        if q is None:
            return None, idx
        q_prev = q
        set_q(q, grip_open if idx > len(pts) * 0.4 else grip_open)
        best = min(best, min_dist(cups))
    for i in range(1, 31):
        qi = q_prev + (LONG_REST_Q[:5] - q_prev) * i / 30
        set_q(qi, LONG_REST_Q[5])
        best = min(best, min_dist(cups))
    return best, len(pts)


rows = []
ranked = sorted(exact, key=lambda k: -rest[k])
for (a, b) in ranked[:5]:
    per = {}
    for sq in squares:
        r_, n_ = path_check(a, b, sq, board_top + 0.14)
        per[sq] = None if r_ is None else round(r_ * 1000, 1)
    ok = [v for v in per.values() if v is not None]
    row = dict(a_mm=a, b_mm=b, rest_clearance_mm=round(rest[(a, b)] * 1000, 1), path_min_clearance_mm=(min(ok) if ok else None), squares_ik_failed=[s for s, v in per.items() if v is None], per_square_mm=per)
    rows.append(row)
    print("CUP path", json.dumps(row), flush=True)
json.dump(dict(rest=[dict(a=a, b=b, mm=round(v * 1000, 1)) for (a, b), v in rest.items()], paths=rows, reachable=reachable, exact=exact), open(out / "cup_analysis.json", "w"), indent=1)

# ---------------------------------------------------------------- 3. camera at the rest pose
best = max(rows, key=lambda r: (r["path_min_clearance_mm"] or -1, r["rest_clearance_mm"])) if rows else None
if best:
    a, b = best["a_mm"], best["b_mm"]
    cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "r0_wrist")
    if cam < 0:
        cam = next(i for i in range(m.ncam) if "wrist" in m.camera(i).name)
    qn = [n for n in w.names if "_Q_" in n][0]
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, qn)
    adr = m.jnt_qposadr[m.body_jntadr[bid]]
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.image as mim
    res = {}
    for label, with_piece in (("empty", False), ("queen_in_cup", True)):
        set_q(LONG_REST_Q[:5], LONG_REST_Q[5])
        if with_piece:
            d.qpos[adr:adr + 3] = [pan[0] + a / 1000.0, pan[1] + b / 1000.0, plate_z + FLOOR + 0.002]
            d.qpos[adr + 3:adr + 7] = [1, 0, 0, 0]
        else:
            d.qpos[adr:adr + 3] = [pan[0] + 0.5, pan[1] + 0.5, 0.03]
        mujoco.mj_forward(m, d)
        r = mujoco.Renderer(m, 480, 640)
        r.update_scene(d, camera=cam)
        img = r.render().copy(); r.close()
        mim.imsave(out / f"cup_wrist_{label}_a{a}_b{b}.png", img)
        # frustum test for the cup centre
        cpos = d.cam_xpos[cam]; cR = d.cam_xmat[cam].reshape(3, 3)
        pc = np.array([pan[0] + a / 1000.0, pan[1] + b / 1000.0, plate_z + FLOOR + WH / 2]) - cpos
        pcam = cR.T @ pc
        fovy = np.deg2rad(m.cam_fovy[cam]); fy = 240 / np.tan(fovy / 2)
        px = (320 + fy * pcam[0] / -pcam[2], 240 - fy * pcam[1] / -pcam[2]) if pcam[2] < 0 else None
        res[label] = dict(px=None if px is None else [round(float(px[0]), 1), round(float(px[1]), 1)], depth_mm=round(float(-pcam[2]) * 1000, 1), in_frame=bool(px is not None and 0 <= px[0] < 640 and 0 <= px[1] < 480), cam_pos_mm=[round(float(x) * 1000, 1) for x in cpos])
    print("CUP camera", json.dumps(dict(a_mm=a, b_mm=b, **res)), flush=True)
