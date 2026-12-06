"""Export an ik_chess Trace (.npz) to a compact web-viewer bundle: meshes.json (static scene, quantised meshes taken from OUR
MuJoCo model) + <game>.json (per-frame joints, piece keyframes, moves, stats, TCP path, torque estimate).

python ik_chess/viewer/export_bundle.py TRACE.npz --out ik_chess/viewer/data --name azgame --pgn games/x.pgn \
    --title "AlphaZero vs Stockfish 8" --players "AlphaZero,Stockfish 8" [--log x_log.json] [--dt 0.08]
All geometry/layout is read from the trace meta + rebuilt model; nothing is hard-coded."""
from __future__ import annotations

import argparse, base64, hashlib, json, pickle, re, sys
from pathlib import Path

import mujoco
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np

STALL = 2.94      # N m, STS3215 at 12 V (scene._tweak_arm forcerange)
GT = {int(k): v for k, v in {mujoco.mjtGeom.mjGEOM_PLANE: "plane", mujoco.mjtGeom.mjGEOM_SPHERE: "sphere", mujoco.mjtGeom.mjGEOM_CAPSULE: "capsule",
      mujoco.mjtGeom.mjGEOM_CYLINDER: "cylinder", mujoco.mjtGeom.mjGEOM_BOX: "box", mujoco.mjtGeom.mjGEOM_MESH: "mesh"}.items()}


def b64(a):
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()


def r(a, n=5):
    return [round(float(x), n) for x in np.atleast_1d(a)]


def quant_mesh(model, mid, smooth):
    a, n = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
    f0, fn = model.mesh_faceadr[mid], model.mesh_facenum[mid]
    v = model.mesh_vert[a:a + n].astype(np.float64)
    f = model.mesh_face[f0:f0 + fn].astype(np.int64)
    lo, hi = v.min(0), v.max(0)
    sc = np.maximum(hi - lo, 1e-9)
    q = np.round((v - lo) / sc * 65535).astype(np.uint16)
    i32 = n > 65535
    return dict(lo=r(lo, 7), sc=r(sc, 7), n=int(n), i32=bool(i32), smooth=smooth, v=b64(q),
                f=b64(f.astype(np.uint32 if i32 else np.uint16)))


def build_static(model, meta):
    nbody = model.nbody
    pieces = {}
    bodies = []
    for b in range(nbody):
        nm = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b)
        jn = model.body_jntnum[b]
        jt = jp = ja = qadr = None
        if jn:
            j = model.body_jntadr[b]
            t = int(model.jnt_type[j])
            jt = {0: "free", 3: "hinge", 2: "slide"}[t]
            jp, ja, qadr = r(model.jnt_pos[j], 6), r(model.jnt_axis[j], 6), int(model.jnt_qposadr[j])
        bodies.append(dict(name=nm, parent=int(model.body_parentid[b]) if b else -1, pos=r(model.body_pos[b], 6),
                           quat=r(model.body_quat[b], 6), jt=jt, jp=jp, ja=ja, qadr=qadr))
        if re.fullmatch(r"[wb]_[PNBRQK]_\d", nm or ""):
            pieces[nm] = b
    meshes, mhash, geoms = {}, {}, []
    for g in range(model.ngeom):
        if model.geom_group[g] == 3 or model.geom_rgba[g][3] == 0:
            continue
        t = GT.get(int(model.geom_type[g]))
        if t is None or t == "plane":
            continue
        b = int(model.geom_bodyid[g])
        mat = model.geom_matid[g]
        rgba = model.mat_rgba[mat] if mat >= 0 else model.geom_rgba[g]
        d = dict(body=b, type=t, pos=r(model.geom_pos[g], 6), quat=r(model.geom_quat[g], 6), rgba=r(rgba, 3),
                 name=mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "")
        if t == "mesh" and bodies[b]["jt"] == "free":
            continue          # pieces are rebuilt in the viewer from piece_profiles (Staunton visuals), poses come from the trace
        if t == "mesh":
            mid = int(model.geom_dataid[g])
            smooth = bodies[b]["name"] in pieces or bodies[b]["jt"] == "free"
            q = quant_mesh(model, mid, smooth)
            h = hashlib.md5((q["v"] + q["f"]).encode()).hexdigest()[:12]
            if h not in meshes:
                meshes[h] = q
            d["mesh"] = h
        else:
            d["size"] = r(model.geom_size[g], 6)
        geoms.append(d)
    cams = []
    for c in range(model.ncam):
        cams.append(dict(name=mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_CAMERA, c), body=int(model.cam_bodyid[c]),
                         pos=r(model.cam_pos[c], 6), quat=r(model.cam_quat[c], 6), fovy=float(model.cam_fovy[c])))
    return dict(meshes=meshes, bodies=bodies, geoms=geoms, cams=cams, scenery=build_scenery(model)), pieces


def _tex_url(model, texid, max_px=None, quality=88):
    """MuJoCo 2D texture -> JPEG data URL (optionally downscaled so the longest side is max_px)."""
    import cv2
    w, h, c, adr = int(model.tex_width[texid]), int(model.tex_height[texid]), int(model.tex_nchannel[texid]), int(model.tex_adr[texid])
    img = np.asarray(model.tex_data[adr:adr + w * h * c], np.uint8).reshape(h, w, c)
    if max_px and max(w, h) > max_px:
        k = max_px / max(w, h)
        img = cv2.resize(img, (max(1, int(w * k)), max(1, int(h * k))), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", np.ascontiguousarray(img[:, :, ::-1] if c == 3 else img), [cv2.IMWRITE_JPEG_QUALITY, quality])
    return "data:image/jpeg;base64," + base64.b64encode(buf.tobytes()).decode()


def build_scenery(model):
    """The studio look of envscene.py (issue #101) as data the viewer can use: oak table texture, per-square veneer patches, the frame-top
    texture (cherry veneer with the file letters / rank numbers baked in), fog / backdrop colour. Empty dict when the model has no textures
    (IK_SCENERY=0 or an older scene): the viewer then falls back to its procedural look."""
    def tex_of(matname):
        mid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MATERIAL, matname)
        if mid < 0:
            return None, None
        t = int(model.mat_texid[mid][1])           # mjTEXROLE_RGB
        return (t if t >= 0 else None), mid

    tt, mt_ = tex_of("m_floor")
    ft, _ = tex_of("m_frame_top")
    if tt is None or ft is None:
        return {}
    sc = dict(table=_tex_url(model, tt, 512), table_repeat=[float(x) for x in model.mat_texrepeat[mt_]],
              frame_top=_tex_url(model, ft, 1024), fog=r(model.vis.rgba.fog[:3], 3), sq={}, sq_tex=[])
    mid_of = {}
    for g in range(model.ngeom):
        nm = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if nm.startswith("sq_") and model.geom_matid[g] >= 0:
            m = int(model.geom_matid[g])
            t = int(model.mat_texid[m][1])
            if t >= 0:
                if m not in mid_of:
                    mid_of[m] = len(sc["sq_tex"])
                    sc["sq_tex"].append(_tex_url(model, t, 96, 85))
                sc["sq"][nm] = mid_of[m]
    st, _ = tex_of("m_slab")
    if st is not None:
        sc["slab"] = _tex_url(model, st, 256)
    return sc


def tilt_deg(q):
    w, x, y, z = q
    return float(np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1))))


def plies_from_caps(caps):
    runs, start = [], 0
    for i in range(1, len(caps) + 1):
        if i == len(caps) or caps[i] != caps[start]:
            runs.append((start, i - 1, str(caps[start])))
            start = i
    return runs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("trace")
    ap.add_argument("--out", required=True)
    ap.add_argument("--name", required=True)
    ap.add_argument("--pgn")
    ap.add_argument("--log")
    ap.add_argument("--title", default="")
    ap.add_argument("--players", default="White,Black")
    ap.add_argument("--dt", type=float, default=None, help="seconds per trace frame (every x control dt)")
    ap.add_argument("--label", default="")
    ap.add_argument("--no-static", action="store_true")
    a = ap.parse_args()
    from ik_chess import scene
    z = np.load(a.trace)
    meta = pickle.loads(z["meta"].tobytes())
    if a.dt is None:
        a.dt = float(z["frame_period_s"]) if "frame_period_s" in z.files else 0.08
    Q = z["q"].astype(np.float64)
    caps = [str(c) for c in z["cap"]]
    N = len(Q)
    model, mt = scene.build(meta["layout"], arm=meta["arm"], style=meta["style"])
    L = meta["layout"]
    d = mujoco.MjData(model)
    static, pieces = build_static(model, meta)
    nrob = len(mt["robots"])
    jadr = [x for rb in mt["robots"] for x in rb["qadr"]] + ([int(model.joint("btn_w_j").qposadr[0]), int(model.joint("btn_b_j").qposadr[0])] if L.has_clock else [])
    vadr = [x for rb in mt["robots"] for x in rb["vadr"]]
    static["robots"] = [dict(prefix=rb["prefix"], gbody=rb["gbody"], site=r(model.site_pos[rb["site"]], 6),
                             sitebody=int(model.site_bodyid[rb["site"]]), wrist_cam=rb["cam"]) for rb in mt["robots"]]
    static["layout"] = dict(square=L.square, border=L.border, board_thick=L.board_thick, center=list(L.center), yaw_deg=L.yaw_deg,
                            robots=[list(x) for x in L.robots], robot_white=list(L.robot_white), clock_center=list(L.clock_center))
    from ik_chess import pieces as PC
    from ik_chess.geometry import PIECE_NAMES
    static["piece_profiles"] = {k: dict(name=v, pts=[[round(z_, 6), round(r_, 6)] for z_, r_ in PC.profile_points(v, L.piece_scale, L.piece_set)])
                                for k, v in PIECE_NAMES.items()}
    wi = [i for i, w_ in enumerate(L.robot_white) if w_][0]
    bi = 1 - wi
    dv = np.array(L.robots[bi][:2]) - np.array(L.robots[wi][:2])       # each side's pieces face the opposing robot
    ang = float(np.arctan2(dv[1], dv[0]))
    static["facing"] = dict(w=ang, b=ang + np.pi)
    static["arm"] = meta["arm"]
    static["pieces"] = {k: v for k, v in pieces.items()}
    # ---- per-frame pass ----------------------------------------------------------------------
    tcp = np.zeros((N, nrob, 3), np.float32)
    for i in range(N):
        d.qpos[:] = Q[i]
        mujoco.mj_kinematics(model, d)
        for k, rb in enumerate(mt["robots"]):
            tcp[i, k] = d.site_xpos[rb["site"]]
    # torque estimate (inverse dynamics on smoothed trajectory, arm DoFs; contact not modelled beyond mj_inverse)
    from scipy.ndimage import gaussian_filter1d
    J = Q[:, jadr[:6 * nrob]]
    from scipy.signal import savgol_filter
    win = min(11, N - (1 - N % 2)) if N >= 5 else 3
    Js = savgol_filter(J, win, 3, axis=0, mode="interp")
    V = savgol_filter(J, win, 3, deriv=1, delta=a.dt, axis=0, mode="interp")
    A = savgol_filter(J, win, 3, deriv=2, delta=a.dt, axis=0, mode="interp")
    tq = np.zeros((N, 6 * nrob), np.float32)
    for i in range(N):
        d.qpos[:] = Q[i]
        d.qpos[jadr[:6 * nrob]] = Js[i]
        d.qvel[:] = 0
        d.qacc[:] = 0
        d.qvel[vadr] = V[i]
        d.qacc[vadr] = A[i]
        mujoco.mj_inverse(model, d)
        tq[i] = d.qfrc_inverse[vadr]
    pct_signed = np.clip(tq / STALL * 100, -100, 100)      # actuators cannot exceed stall: anything above is estimator noise
    game_exact = False
    if "qfrc_actuator" in z.files:     # recorded servo torque from the sim (saturates at stall)
        pct_signed = np.clip(z["qfrc_actuator"].astype(np.float64)[:, :6 * nrob] / STALL * 100, -100, 100)
        game_exact = True
    elif "ctrl" in z.files:      # exact: the position actuators' own force (clamped to forcerange) given the recorded targets
        C = z["ctrl"].astype(np.float64)
        Vq = np.gradient(J, a.dt, axis=0)
        acts = [x for rb in mt["robots"] for x in rb["act"]]
        for i in range(N):
            d.qpos[:] = Q[i]
            d.qvel[:] = 0
            d.qvel[vadr] = Vq[i]
            d.ctrl[acts] = C[i]
            mujoco.mj_forward(model, d)
            pct_signed[i] = d.actuator_force[acts] / STALL * 100
        game_exact = True
    # ---- piece keyframes ---------------------------------------------------------------------
    pk = {}
    for nm, b in pieces.items():
        adr = int(model.jnt_qposadr[model.body_jntadr[b]])
        P = Q[:, adr:adr + 7]
        ch = np.zeros(N, bool)
        ch[1:] = (np.abs(P[1:, :3] - P[:-1, :3]).max(1) > 2e-5) | (np.abs(P[1:, 3:] - P[:-1, 3:]).max(1) > 2e-4)
        keep = ch.copy()
        keep[:-1] |= ch[1:]
        keep[0] = keep[-1] = True
        idx = np.nonzero(keep)[0]
        pk[nm] = dict(f=idx.tolist(), p=b64(P[idx].astype(np.float32)), n=len(idx))
    # ---- moves ---------------------------------------------------------------------------------
    import chess, chess.pgn
    moves_out = []
    runs = plies_from_caps(caps)
    mv_list = []
    if a.pgn:
        g = chess.pgn.read_game(open(a.pgn))
        mv_list = list(g.mainline_moves())
    board = chess.Board()
    logs = {}
    if a.log:
        for p in json.load(open(a.log))["plies"]:
            logs[p["ply"]] = p

    def sq_xy(sqn):
        return np.array(L.square_xyz(sqn)[:2])

    def nearest(sqn, f):
        best, bd = None, 0.02
        for nm in pieces:
            dd = np.linalg.norm(pose(nm, f)[:2] - sq_xy(sqn))
            if dd < bd and pose(nm, f)[2] < 0.1:
                best, bd = nm, dd
        return best

    def pose(nm, f):
        adr = int(model.jnt_qposadr[model.body_jntadr[pieces[nm]]])
        return Q[f, adr:adr + 7]
    for ply, (f0, f1, cap) in enumerate(runs, 1):
        m = dict(ply=ply, f0=int(f0), f1=int(f1), caption=cap.split("\n")[-1])
        mm = re.search(r"Move (\d+)(\.+) (\S+)", cap)
        m["san"] = mm.group(3) if mm else ""
        m["side"] = "b" if mm and mm.group(2) == "..." else "w"
        if ply <= len(mv_list):
            mv = mv_list[ply - 1]
            san = board.san(mv)
            fr, to = chess.square_name(mv.from_square), chess.square_name(mv.to_square)
            m.update(san=san, frm=fr, to=to, capture=board.is_capture(mv), castle=board.is_castling(mv))
            mover = nearest(fr, f0)
            victim = nearest(to, f0) if board.is_capture(mv) else None
            if board.is_en_passant(mv):
                victim = nearest(chess.square_name(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square))), f0)
            rob = 1 if (m["side"] == "w") == bool(L.robot_white[1]) else 0
            m["robot"] = rob
            if mover:
                pe = pose(mover, f1)
                m["err_mm"] = float(np.linalg.norm(pe[:2] - sq_xy(to)) * 1000)
                m["tilt"] = tilt_deg(pe[3:])
                if victim:
                    m["victim"] = victim
                # knocks: any other board piece displaced > 5 mm or tilted > 15 deg between ply start and end
                kn = []
                skip = {mover, victim}
                if board.is_castling(mv):
                    rf = chess.square_name(chess.square(7 if chess.square_file(mv.to_square) == 6 else 0, chess.square_rank(mv.from_square)))
                    skip.add(nearest(rf, f0))
                for nm in pieces:
                    if nm in skip or pose(nm, f0)[2] > 0.1 or pose(nm, f0)[1] < -5:
                        continue
                    p0, p1 = pose(nm, max(f0 - 1, 0)), pose(nm, f1)
                    if np.linalg.norm(p1[:2] - p0[:2]) > 0.005 or tilt_deg(p1[3:]) > 15:
                        kn.append(nm)
                m["knocks"] = kn
            board.push(mv)
        if m.get("err_mm", 0) > 20 or m.get("tilt", 0) > 20:
            m["failed"] = True          # piece not on its square at the end of the ply: aborted / failed grasp, not a placement error
        lg = logs.get(ply)
        if lg:
            m.update(failed=(not lg.get("ok", True)) or m.get("failed", False), retries=lg.get("retries"), sim_s=lg.get("sim_s"), log_err_mm=lg.get("err_mm"), log_knocked=lg.get("knocked"),
                     log_tilt=lg.get("max_tilt"), ok=lg.get("ok"))
        moves_out.append(m)
    plan = json.loads(str(z["plan"])) if "plan" in z.files else []
    game = dict(title=a.title, players=a.players.split(","), dt=a.dt, n=N, nrob=nrob, jn=["pan", "lift", "elbow", "wrist", "roll", "grip"],
                stall=STALL, tq_exact=game_exact, jq=b64(Q[:, jadr].astype(np.float32)), ncj=len(jadr), tcp=b64(tcp),
                tq=b64(np.clip(pct_signed, -127, 127).round().astype(np.int8)), moves=moves_out, pieces=pk, plan=plan)
    if "clk" in z.files and len(z["clk"]) == N:       # the working clock's state per frame (clock.ChessClock.row): remaining w/b, turn, flags, depths, presses
        game["clk"] = b64(z["clk"].astype(np.float32))
        game["clk_n"] = int(z["clk"].shape[1])
    if "clock_events" in z.files:
        game["clock_events"] = json.loads(str(z["clock_events"]))
    if "ctrl" in z.files:
        game["ctrl"] = b64(z["ctrl"].astype(np.float32))
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    if not a.no_static:
        (out / "meshes.json").write_text(json.dumps(static, separators=(",", ":")))
    (out / f"{a.name}.json").write_text(json.dumps(game, separators=(",", ":")))
    ip = out / "index.json"
    idx = json.loads(ip.read_text()) if ip.exists() else dict(games=[])
    idx["jmap"] = {str(q): i for i, q in enumerate(jadr)}
    idx["robotNames"] = ["White" if w else "Black" for w in L.robot_white]
    idx["games"] = [g_ for g_ in idx["games"] if g_["file"] != f"{a.name}.json"] + [dict(file=f"{a.name}.json", label=a.label or a.title or a.name)]
    ip.write_text(json.dumps(idx, indent=1))
    for f in out.glob("*.json"):
        print(f, round(f.stat().st_size / 1e6, 2), "MB")
    errs = [m["err_mm"] for m in moves_out if "err_mm" in m]
    print("plies", len(moves_out), "err mean/max", np.mean(errs) if errs else None, max(errs) if errs else None,
          "knocks", sum(len(m.get("knocks", [])) for m in moves_out))


if __name__ == "__main__":
    main()
