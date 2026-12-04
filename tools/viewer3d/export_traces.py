"""Motion traces for the viewer's Play tab.

Convert a recorded sim trace (ik_chess Trace .npz, e.g. from tools/viewer3d/record_trace.py) to a compact trajectory JSON next to this file:
    PYTHONPATH= .venv/bin/python tools/viewer3d/export_traces.py TRACE.npz --id e7e5_long57 --title "e7-e5 with the clock press, long arm" [--json TRACE.json]
export_viewer.py then copies every tools/viewer3d/traces/*.traj.json into data/traj/ (so a re-export needs no simulator) and lists them in scene.json.

Format (all metres / radians, world Z up): arm joints per frame, piece pose keyframes (only frames where a piece moved), clock-button depth per frame, the static scenery
(boards, squares, tray, clock body) as primitives taken from the SAME compiled MuJoCo scene, the arm base pose, and the piece profiles to lathe."""
from __future__ import annotations

import argparse
import json
import pickle
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src" / "robot" / "arms"))
TRAJ_DIR = HERE / "traces"


def r(a, n=4):
    return [round(float(x), n) for x in np.atleast_1d(a)]


def convert(npz: Path, tid: str, title: str, note: str = "", meta_json: Path | None = None):
    import mujoco
    from ik_chess import pieces as PC
    from ik_chess import scene
    from ik_chess.geometry import PIECE_NAMES
    z = np.load(npz, allow_pickle=True)
    meta = pickle.loads(z["meta"].tobytes())
    Q = z["q"].astype(np.float64)
    dt = float(z["frame_period_s"]) if "frame_period_s" in z.files else 0.08
    scene.apply_joint_limits(meta["arm"])
    model, mt = scene.build(meta["layout"], arm=meta["arm"], style=meta["style"])
    L = meta["layout"]
    d = mujoco.MjData(model)
    d.qpos[:] = Q[0]
    mujoco.mj_kinematics(model, d)
    rb = mt["robots"][0]
    qadr = [int(x) for x in rb["qadr"]]
    names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b) or "" for b in range(model.nbody)]
    prefix = rb["prefix"]
    arm_bodies = {b for b in range(model.nbody) if names[b].startswith(prefix)}
    # arm base pose (world)
    bid = model.body(prefix + "base").id
    Rm = d.xmat[bid].reshape(3, 3)
    q4 = np.zeros(4)
    mujoco.mju_mat2Quat(q4, Rm.flatten())
    base = dict(pos=r(d.xpos[bid], 5), quat=r(q4, 6))
    # pieces
    pieces = {nm: b for b, nm in enumerate(names) if re.fullmatch(r"[wb]_[PNBRQK]_\d", nm)}
    pk = {}
    for nm, b in pieces.items():
        adr = int(model.jnt_qposadr[model.body_jntadr[b]])
        P = Q[:, adr:adr + 7]
        ch = np.zeros(len(Q), bool)
        ch[1:] = (np.abs(P[1:, :3] - P[:-1, :3]).max(1) > 2e-5) | (np.abs(P[1:, 3:] - P[:-1, 3:]).max(1) > 2e-4)
        keep = ch.copy()
        keep[:-1] |= ch[1:]
        keep[0] = keep[-1] = True
        idx = np.nonzero(keep)[0]
        pk[nm] = dict(f=idx.tolist(), p=[r(P[i], 5) for i in idx])
    # clock buttons: slide joints btn_w_j / btn_b_j; their bodies move, their geoms ride along
    btn = {}
    for nm in ("btn_w_j", "btn_b_j"):
        j = model.joint(nm)
        btn[nm] = dict(body=names[int(model.jnt_bodyid[j.id])], axis=r(model.jnt_axis[j.id], 4), qadr=int(model.jnt_qposadr[j.id]))
    moving = {v["body"] for v in btn.values()}
    # static scenery as world primitives (everything that is not the arm, a piece or a button)
    GT = {int(k): v for k, v in {mujoco.mjtGeom.mjGEOM_SPHERE: "sphere", mujoco.mjtGeom.mjGEOM_CAPSULE: "capsule", mujoco.mjtGeom.mjGEOM_CYLINDER: "cylinder", mujoco.mjtGeom.mjGEOM_BOX: "box"}.items()}
    scen = []
    for g in range(model.ngeom):
        b = int(model.geom_bodyid[g])
        if b in arm_bodies or names[b] in pieces or model.geom_group[g] == 3 or model.geom_rgba[g][3] == 0:
            continue
        t = GT.get(int(model.geom_type[g]))
        if t is None:
            continue
        gname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if gname.startswith(("ck_", "clock_lcd", "frame_top")):      # clock digits and the textured frame plate: textures are not carried over
            continue
        mat = model.geom_matid[g]
        rgba = model.mat_rgba[mat] if mat >= 0 else model.geom_rgba[g]
        mq = re.fullmatch(r"sq_([a-h])([1-8])", gname)
        if mq:                                                        # square colours: the scene style's light / dark (a1 is dark)
            st = scene.STYLES[meta["style"]]
            rgba = st["dark"] if (ord(mq.group(1)) - 97 + int(mq.group(2)) - 1) % 2 == 0 else st["light"]
        e = dict(type=t, size=r(model.geom_size[g], 5), rgba=r(rgba, 3), name=mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "")
        if names[b] in moving:                       # button: pose in its body frame (the viewer slides the body)
            e.update(body=names[b], pos=r(model.geom_pos[g], 5), quat=r(model.geom_quat[g], 6))
        else:
            Rg = d.geom_xmat[g].reshape(3, 3)
            qq = np.zeros(4)
            mujoco.mju_mat2Quat(qq, Rg.flatten())
            e.update(pos=r(d.geom_xpos[g], 5), quat=r(qq, 6))
        scen.append(e)
    btn_pose = {v["body"]: r(d.xpos[model.body(v["body"]).id], 5) for v in btn.values()}
    # per-frame arrays
    J = Q[:, qadr]
    depth = {k: r(Q[:, v["qadr"]], 5) for k, v in btn.items()}
    caps = [str(c) for c in z["cap"]] if "cap" in z.files else []
    events = []
    if "clock_events" in z.files:
        try:
            events = json.loads(str(z["clock_events"]))
        except Exception:      # noqa: BLE001
            events = []
    prof = {k: [[round(a, 6), round(b_, 6)] for a, b_ in PC.profile_points(v, L.piece_scale, L.piece_set)] for k, v in PIECE_NAMES.items()}
    out = dict(id=tid, title=title, note=note, dt=dt, n=int(len(Q)), arm=meta["arm"], joints=["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"],
               q=[r(x, 4) for x in J], base=base, pieces=pk, buttons=dict(depth=depth, axis={v["body"]: v["axis"] for v in btn.values()}, rest=btn_pose,
                                                                         names={k: v["body"] for k, v in btn.items()}),
               scenery=scen, piece_profiles=prof, captions=[[i, c.split("\n")[-1]] for i, c in enumerate(caps) if i == 0 or c != caps[i - 1]], clock_events=events,
               layout=dict(square=L.square, border=L.border, board_thick=L.board_thick, center=list(L.center), yaw_deg=L.yaw_deg, piece_set=str(L.piece_set)),
               source=dict(trace=Path(npz).name, recorder="tools/viewer3d/record_trace.py (ik_chess Trace, executed joint stream)"))
    if meta_json and Path(meta_json).exists():
        out["result"] = json.loads(Path(meta_json).read_text())
    return out


def add_all(sc, out, model, args):
    """Copy tools/viewer3d/traces/*.traj.json into data/traj/ and list them (title, frames, duration) in scene.json."""
    sc["trajectories"] = []
    (out / "traj").mkdir(exist_ok=True)
    ct = carriage_traverse(sc)
    (out / "traj" / "carriage_traverse.traj.json").write_text(json.dumps(ct, separators=(",", ":")))
    sc["trajectories"].append(dict(id=ct["id"], title=ct["title"], file="traj/carriage_traverse.traj.json", n=ct["n"], dt=ct["dt"], duration_s=round(ct["n"] * ct["dt"], 1), note=ct["note"], kind="carriage"))
    for f in sorted(TRAJ_DIR.glob("*.traj.json")):
        d = json.loads(f.read_text())
        (out / "traj" / f.name).write_text(json.dumps(d, separators=(",", ":")))
        sc["trajectories"].append(dict(id=d["id"], title=d["title"], file=f"traj/{f.name}", n=d["n"], dt=d["dt"], duration_s=round(d["n"] * d["dt"], 1), note=d.get("note", "")))


def carriage_traverse(sc, dt=0.1):
    """ILLUSTRATIVE (not a recorded run): the carriage visiting the four row-1 boards of the lean B-wood layout with the sim's own speed limits (v 0.07 m/s, a 0.4 m/s2,
    ik_chess/geometry.py rail_v_max / rail_a_max), the arm folding to its rest pose for each hop and unfolding facing row 1 (pan -90 deg) at every stop."""
    S = sc["simul"]
    C = S["carriage"]
    vmax, amax = C["v_max_m_s"] * 1000.0, C["a_max_m_s2"] * 1000.0          # mm/s, mm/s2
    stops = [b["centre_x_mm"] if "centre_x_mm" in b else b["centre_x"] for b in sorted(S["boards"], key=lambda b: (b["row"], b["index"])) if b["row"] == 1]
    rest = np.array(sc["presets"]["PARKED (long arm)"]["q"])
    work = np.array([-np.pi / 2, -0.6796, -0.4111, 1.6582, 0.0456, 0.35])
    frames, xs, notes = [], [], []

    def hold(q, x, T, note):
        for _ in range(int(T / dt)):
            frames.append(q.copy()); xs.append(x); notes.append(note)

    def blend(q0, q1, x, T, note):
        n = max(1, int(T / dt))
        for i in range(n):
            u = 0.5 - 0.5 * np.cos(np.pi * (i + 1) / n)
            frames.append(q0 + (q1 - q0) * u); xs.append(x); notes.append(note)

    hold(work, stops[0], 2.0, f"stop at board 1 (x = {stops[0]:.0f} mm), arm facing row 1")
    for a, b in zip(stops[:-1], stops[1:]):
        blend(work, rest, a, 1.5, "folding to the rest pose for the hop")
        dist = abs(b - a)
        tacc = vmax / amax
        if dist < vmax * tacc:
            tacc = (dist / amax) ** 0.5
            vpk = amax * tacc
            tcr = 0.0
        else:
            vpk = vmax
            tcr = (dist - vmax * tacc) / vmax
        T = 2 * tacc + tcr
        for i in range(int(T / dt) + 1):
            t = min(i * dt, T)
            if t < tacc:
                dd = 0.5 * amax * t * t
            elif t < tacc + tcr:
                dd = 0.5 * amax * tacc * tacc + vpk * (t - tacc)
            else:
                u = T - t
                dd = dist - 0.5 * amax * u * u
            frames.append(rest.copy()); xs.append(a + np.sign(b - a) * dd); notes.append(f"carriage travelling at up to {vpk / 1000:.2f} m/s")
        blend(rest, work, b, 1.5, "unfolding facing row 1")
        hold(work, b, 2.0, f"stop at x = {b:.0f} mm")
    return dict(id="carriage_traverse", kind="carriage", title="B-wood carriage traverse, boards 1 to 4 (illustrative)", dt=dt, n=len(frames), joints=sc["arm"]["joints"],
                q=[r(x, 4) for x in frames], carriage_x_mm=[round(float(x), 1) for x in xs], notes=notes,
                note="ILLUSTRATIVE, not a recorded run: carriage kinematics from the sim limits (0.07 m/s, 0.4 m/s2), arm poses scripted. Nothing has been built or run on a real rail.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("trace")
    ap.add_argument("--id", required=True)
    ap.add_argument("--title", required=True)
    ap.add_argument("--note", default="")
    ap.add_argument("--json", help="the recorder's result JSON (<trace>.json) to attach")
    a = ap.parse_args()
    d = convert(Path(a.trace), a.id, a.title, a.note, Path(a.json) if a.json else Path(a.trace + ".json"))
    TRAJ_DIR.mkdir(exist_ok=True)
    p = TRAJ_DIR / f"{a.id}.traj.json"
    p.write_text(json.dumps(d, separators=(",", ":")))
    print(p, round(p.stat().st_size / 1e3), "kB", d["n"], "frames", d["n"] * d["dt"], "s")


if __name__ == "__main__":
    main()
