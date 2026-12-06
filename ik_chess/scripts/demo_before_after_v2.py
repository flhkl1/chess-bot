"""Silent before/after demo video, standing spec (user, 2026-11-23): the BEFORE run lets the physics play out (tracking abort disabled, SIM ONLY: record with --no-monitor), then
the camera ORBITS the failure point (frame frozen), then two REPLAYS at 0.5x from different close-up angles; then the AFTER run at 1x and the same close-up at the same moment (0.5x).
1080p, EGL, 8x MSAA, CRF 18, 25 fps, 1x real time (a trace frame is 0.08 s: interp 2), no audio.
    MUJOCO_GL=egl python demo_before_after_v2.py OUT.mp4 BEFORE.npz AFTER.npz --title .. --sub .. --lb "HEAD|l2|l3" --la "HEAD|l2|l3" --explain ".." --focus "body:shoulder,lower_arm" [--dist 0.55]
focus: body:<substr>,<substr> = mean position of the bodies of robot r0_ whose name contains each substring; geom:<name>. Failure frame = BEFORE.json fail_frame (the frame where the
real monitor would have fired), else the last moving frame."""
import argparse, json, os, pickle, shutil, subprocess, tempfile
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("out"); ap.add_argument("before"); ap.add_argument("after")
ap.add_argument("--title", required=True); ap.add_argument("--sub", default="")
ap.add_argument("--lb", required=True); ap.add_argument("--la", required=True)
ap.add_argument("--explain", required=True); ap.add_argument("--failure", default="THE FAILURE: the arm is jammed")
ap.add_argument("--before-result", default=None, help="override the BEFORE result line"); ap.add_argument("--stats", default=None, help="extra BEFORE line")
ap.add_argument("--orbit-offset", type=int, default=None, help="orbit/replay centre = BEFORE fail_frame + this (default: the largest tool-tip deviation up to the trip point)")
ap.add_argument("--contacts", default=None, help="A|B: mark (magenta) the contact points between A and B measured on every recorded pose; A/B: 'arm' = bodies of robot r0_, a geom name, or a body-name substring")
ap.add_argument("--depth-piece", default=None, help="body name of a piece: measure/show how far its lowest point is BELOW the board top (mm) on every pose; replaces the tool-tip markers")
ap.add_argument("--no-stop-banner", action="store_true", help="BEFORE was recorded with the sim safety stop ON: do not print the abort-disabled banner")
ap.add_argument("--orbit-dist", type=float, default=None)
ap.add_argument("--housing-clear", action="store_true", help="measure/show the clearance (mm, negative = inside) between the wrist-camera housing solids and every piece on every pose; housing recoloured orange")
ap.add_argument("--grip-piece", default=None, help="body name of a carried piece: show its tilt (deg) and its distance from --target-square centre (mm) live; orbit at the largest tilt")
ap.add_argument("--target-square", default=None)
ap.add_argument("--after-result", default=None)
ap.add_argument("--stats-after", default=None)
ap.add_argument("--focus", required=True); ap.add_argument("--dist", type=float, default=0.55); ap.add_argument("--elev", type=float, default=-25.0)
ap.add_argument("--az1", type=float, default=135.0); ap.add_argument("--az2", type=float, default=250.0)
ap.add_argument("--orbit-s", type=float, default=7.0); ap.add_argument("--hold", type=float, default=1.5)
a = ap.parse_args()
if a.housing_clear:
    a.depth_piece = "HOUSING"
if a.grip_piece:
    a.depth_piece = a.grip_piece
import mujoco

from ik_chess import scene
from ik_chess.record import Recorder, _render_chunk  # noqa: F401  (Recorder only)

FPS, DT_TRACE = 25, 0.08
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
tmp = tempfile.mkdtemp(dir=os.path.expanduser("~/.cache/claude-scratch/demovideo"))


def esc(s):
    return s.replace("\\", "\\\\").replace(":", "\\:").replace("'", "’").replace("%", "\\%")


def txt(s, x, y, size, color="white", box=True):
    return f"drawtext=fontfile={FONT}:text='{esc(s)}':x={x}:y={y}:fontsize={size}:fontcolor={color}" + (":box=1:boxcolor=black@0.62:boxborderw=10" if box else "")


zb, za = np.load(a.before, allow_pickle=False), np.load(a.after, allow_pickle=False)
jb, ja = json.loads(Path(a.before + ".json").read_text()), json.loads(Path(a.after + ".json").read_text())
meta = pickle.loads(zb["meta"].tobytes())
model, bmeta = scene.build(meta["layout"], arm=meta["arm"], style=meta["style"])
if True:
    model.vis.global_.offwidth, model.vis.global_.offheight = 1920, 1080
    model.vis.quality.offsamples = 8
    model.vis.quality.shadowsize = int(os.environ.get("IK_SHADOW", "8192"))
HG = [g for g in range(model.ngeom) if any(k in (model.geom(g).name or "") for k in ("wristhw", "wristmount", "camera", "cam")) and not (model.geom(g).name or "").startswith(("r1_",))]
PG = [g for g in range(model.ngeom) if model.body(int(model.geom_bodyid[g])).name.startswith(("w_", "b_")) and (model.geom_contype[g] or model.geom_conaffinity[g])]
if a.housing_clear:
    print("housing geoms:", [model.geom(g).name for g in HG], "piece geoms:", len(PG), flush=True)
d = mujoco.MjData(model)


class _W:
    pass


w = _W()
w.m, w.d, w.clock = model, d, type("C", (), {"hooks": []})()
rec = Recorder(w, os.path.join(tmp, "dummy.mp4"), cam="threeq", size=(1920, 1080), fps=FPS, every=1, inset="overhead", crf=12, small_text=True)
rec.proc.stdin.close(); rec.proc.wait()
if a.housing_clear:                                         # after the Recorder: it recolours the arm geoms
    for g in HG:
        model.geom_matid[g] = -1
        model.geom_rgba[g] = [1.0, 0.5, 0.0, 1.0]
r2 = rec.r2
rec.caption = ""
cam = mujoco.MjvCamera()
cam.type = mujoco.mjtCamera.mjCAMERA_FREE


import cv2
RB = bmeta["robots"][0]
d2 = mujoco.MjData(model)
CUR = dict(dev=0.0, plan=None, act=None, on=False, contacts=[])


def housing_pen():
    """-(min distance) in m between the housing solids and any piece: positive = the camera box is INSIDE a piece by that much."""
    best = 0.05
    for g1 in HG:
        for g2 in PG:
            best = min(best, mujoco.mj_geomDistance(model, d, g1, g2, 0.05, None))
    return -best


def piece_depth():
    if a.housing_clear:
        return housing_pen()
    if a.grip_piece:                                        # tilt of the piece (deg/1000, so the shared x1000 formatting shows degrees); the offset from the target square goes to CUR
        bid = model.body(a.grip_piece).id
        R = d.xmat[bid].reshape(3, 3)
        CUR["off"] = float(np.linalg.norm(d.xpos[bid][:2] - np.asarray(meta["layout"].square_xy(a.target_square))[:2]))
        return float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))) / 1000.0
    """how far (m) the lowest collision point of --depth-piece is below the board top on the current pose (negative = above)."""
    bid = model.body(a.depth_piece).id
    zmin = np.inf
    for g in np.flatnonzero(model.geom_bodyid == bid):
        if model.geom_contype[g] == 0 and model.geom_conaffinity[g] == 0:
            continue
        R = d.geom_xmat[g].reshape(3, 3)
        c, h = model.geom_aabb[g, :3], model.geom_aabb[g, 3:]
        zmin = min(zmin, float(d.geom_xpos[g][2] + R[2] @ c - np.abs(R[2]) @ h))
    return float(meta["layout"].board_top - zmin)


def depth_curve(z):
    out = []
    for i in range(len(z["q"]) - 40):
        d.qpos[:] = z["q"][i]
        mujoco.mj_forward(model, d)
        out.append(piece_depth())
    return np.array(out)


def _match(spec, g):
    bn, gn = model.body(int(model.geom_bodyid[g])).name, model.geom(g).name
    return bn.startswith("r0_") if spec == "arm" else (gn == spec or spec in bn)


def contact_points():
    if not a.contacts:
        return []
    sa, sb = a.contacts.split("|")
    out = []
    for i in range(d.ncon):
        c = d.contact[i]
        if c.dist < 0.0005 and ((_match(sa, c.geom1) and _match(sb, c.geom2)) or (_match(sa, c.geom2) and _match(sb, c.geom1))):
            out.append(c.pos.copy())
    return out


def tcp_pair(q, ctrl):
    """actual TCP (from qpos q) and PLANNED/commanded TCP (qpos with the arm joints set to the commanded ctrl) -> (act, plan, dev_m)."""
    d.qpos[:] = q
    mujoco.mj_forward(model, d)
    act = d.site_xpos[RB["site"]].copy()
    d2.qpos[:] = q
    for qa, c in zip(RB["qadr"][:5], ctrl[:5]):
        d2.qpos[qa] = c
    mujoco.mj_kinematics(model, d2)
    mujoco.mj_comPos(model, d2)
    plan = d2.site_xpos[RB["site"]].copy()
    return act, plan, float(np.linalg.norm(act - plan))


def dev_curve(z):
    return np.array([tcp_pair(z["q"][i], z["ctrl"][i])[2] for i in range(len(z["q"]) - 40)])


def _wrap_update(r):
    orig = r.update_scene

    def up(data, camera=None, *args, **kw):
        orig(data, camera=camera, *args, **kw)
        if not CUR["on"]:
            return
        sc = r.scene
        for pt in CUR["contacts"][:12]:
            if sc.ngeom < sc.maxgeom:
                mujoco.mjv_initGeom(sc.geoms[sc.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.009, 0, 0]), np.asarray(pt, float), np.eye(3).ravel(), np.array([1.0, 0.0, 1.0, 1.0], np.float32))
                sc.ngeom += 1
        if a.depth_piece and not a.housing_clear and not a.grip_piece:           # a thin translucent cyan plane at the board-top level around the piece: the base disappearing below it is the sinking
            p0 = d.xpos[model.body(a.depth_piece).id].copy()
            p0[2] = meta["layout"].board_top + 0.0002
            if sc.ngeom < sc.maxgeom:
                mujoco.mjv_initGeom(sc.geoms[sc.ngeom], mujoco.mjtGeom.mjGEOM_BOX, np.array([0.022, 0.022, 0.0001]), p0, np.eye(3).ravel(), np.array([0.0, 0.9, 1.0, 0.45], np.float32))
                sc.ngeom += 1
        if CUR["dev"] > 0.15 or a.depth_piece:
            return
        for pos, rgba, rad in ((CUR["plan"], [0.1, 1.0, 0.2, 0.6], 0.016), (CUR["act"], [1.0, 0.1, 0.05, 1.0], 0.011)):
            if sc.ngeom < sc.maxgeom:
                mujoco.mjv_initGeom(sc.geoms[sc.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([rad, 0, 0]), np.asarray(pos, float), np.eye(3).ravel(), np.array(rgba, np.float32))
                sc.ngeom += 1
        if CUR["dev"] > 0.003 and sc.ngeom < sc.maxgeom:
            mujoco.mjv_initGeom(sc.geoms[sc.ngeom], mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), np.array([1.0, 0.85, 0.1, 0.9], np.float32))
            mujoco.mjv_connector(sc.geoms[sc.ngeom], mujoco.mjtGeom.mjGEOM_CAPSULE, 0.004, np.asarray(CUR["plan"], float), np.asarray(CUR["act"], float))
            sc.ngeom += 1
    r.update_scene = up


_wrap_update(rec.r)
if r2 is not None:
    _wrap_update(r2)


def _cap(img):
    if not CUR["on"]:
        return
    if a.depth_piece:
        dm = 1000 * CUR["depth"]
        if a.grip_piece:
            msg = f"piece tilt from upright: {dm:.1f} deg   (red above 6 deg)"
            cv2.putText(img, msg, (30, 760), cv2.FONT_HERSHEY_DUPLEX, 0.9, (0, 0, 0), 5, cv2.LINE_AA)
            cv2.putText(img, msg, (30, 760), cv2.FONT_HERSHEY_DUPLEX, 0.9, (255, 255, 255) if dm < 6.0 else (255, 90, 90), 2, cv2.LINE_AA)
            return
        msg = (f"camera box vs nearest piece: " + (f"INSIDE it by {dm:.1f} mm" if dm > 0 else f"{-dm:.1f} mm clear") + "   (orange = camera box)") if a.housing_clear else f"piece base below the board surface: {max(dm, 0.0):.2f} mm   (cyan plane = board top)"
        cv2.putText(img, msg, (30, 760), cv2.FONT_HERSHEY_DUPLEX, 0.9, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(img, msg, (30, 760), cv2.FONT_HERSHEY_DUPLEX, 0.9, (255, 255, 255) if dm < (0.0 if a.housing_clear else 1.0) else (255, 90, 90), 2, cv2.LINE_AA)
        return
    msg = f"tool tip vs commanded path: {1000 * CUR['dev']:.1f} mm   (green = planned tip, red = actual tip)" if CUR["dev"] <= 0.15 else "jammed: the servo command has run away (> 150 mm from the planned tip)"
    if a.contacts:
        msg2 = f"magenta = contact between {a.contacts.replace('|', ' and ')} (measured on this pose): {len(CUR['contacts'])} point(s)"
        cv2.putText(img, msg2, (30, 722), cv2.FONT_HERSHEY_DUPLEX, 0.8, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(img, msg2, (30, 722), cv2.FONT_HERSHEY_DUPLEX, 0.8, (255, 120, 255), 2, cv2.LINE_AA)
    cv2.putText(img, msg, (30, 760), cv2.FONT_HERSHEY_DUPLEX, 0.9, (0, 0, 0), 5, cv2.LINE_AA)
    cv2.putText(img, msg, (30, 760), cv2.FONT_HERSHEY_DUPLEX, 0.9, (255, 255, 255) if CUR["dev"] < 0.01 else (255, 90, 90), 2, cv2.LINE_AA)


rec._caption = _cap


def focus_point(z, i):
    d.qpos[:] = z["q"][i]
    mujoco.mj_forward(model, d)
    kind, spec = a.focus.split(":", 1)
    if kind == "gripbase":                                  # the piece's centre, a bit above the base
        return d.xpos[model.body(spec).id].copy() + np.array([0, 0, 0.015])
    if kind == "housing":
        return np.mean([d.geom_xpos[g] for g in HG], axis=0)
    if kind == "piecebase":                                 # the pawn's footprint on the board surface
        p0 = d.xpos[model.body(spec).id].copy()
        p0[2] = meta["layout"].board_top
        return p0
    if kind == "piece":
        return d.xpos[model.body(spec).id].copy()
    if kind == "tcp":                                       # midpoint between the actual and the planned tool tip: the stall is what we want in the middle of the frame
        act, plan, _ = tcp_pair(z["q"][i], z["ctrl"][i])
        return (act + plan) / 2
    if kind == "geom":
        return d.geom_xpos[model.geom(spec).id].copy()
    pts = []
    for sub in spec.split(","):
        ids = [b for b in range(model.nbody) if b and model.body(b).name.startswith("r0_") and sub in model.body(b).name]
        pts.append(np.mean([d.xpos[b] for b in ids], axis=0))
    return np.mean(pts, axis=0)


def render_seg(name, z, seq, camera, inset):
    """seq: list of (trace frame i, blend tt) -> mp4 path; camera: 'threeq' or a callable(k)->MjvCamera."""
    out = os.path.join(tmp, name + ".mp4")
    rec.proc = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(FPS), "-i", "-", "-an",
                                 "-vcodec", "libx264", "-pix_fmt", "yuv420p", "-crf", "12", "-preset", "veryfast", out], stdin=subprocess.PIPE)
    rec.r2 = r2 if inset else None
    Q, n = z["q"], len(z["q"])
    CLK = z["clk"] if "clk" in z.files else None
    for k, (i, tt) in enumerate(seq):
        j = min(i + 1, n - 1)
        q = Q[i] if (tt == 0 or i + 1 >= n) else (1 - tt) * Q[i] + tt * Q[i + 1]
        cc = z["ctrl"][i] if (tt == 0 or i + 1 >= n) else (1 - tt) * z["ctrl"][i] + tt * z["ctrl"][j]
        if not a.depth_piece:
            CUR["act"], CUR["plan"], CUR["dev"] = tcp_pair(q, cc)
        CUR["on"] = True
        d.qpos[:] = q
        mujoco.mj_forward(model, d)
        if a.depth_piece:
            CUR["depth"] = piece_depth()
        CUR["contacts"] = contact_points()
        rec.cam = camera if isinstance(camera, str) else camera(k)
        rec.clk_row = None if CLK is None else CLK[i]
        rec.frame()
    rec.proc.stdin.close(); rec.proc.wait()
    return out


def seq_range(i0, i1, interp):
    return [(i, k / interp) for i in range(i0, i1) for k in range(interp)]


nb, na = len(zb["q"]) - 40, len(za["q"]) - 40
dev_b, dev_a = (depth_curve(zb), depth_curve(za)) if a.depth_piece else (dev_curve(zb), dev_curve(za))
print("tool-tip deviation peak before/after mm:", 1000 * dev_b.max(), 1000 * dev_a.max(), "at frame", int(dev_b.argmax()), flush=True)               # drop the 40 held frames the recorder appends
ff = jb.get("fail_frame")
fo = min(nb - 1, (ff if ff is not None else nb - 30) + 25)  # the orbit freezes a moment after the failure so its consequence has developed
trip = (ff if ff is not None else nb - 1) + 10
if a.depth_piece:
    trip = nb - 1               # up to a few frames after the sim monitor would have fired (later the jammed servo's command runs away)
fo = int(dev_b[:trip + 1].argmax()) if a.orbit_offset is None else min(nb - 1, ff + a.orbit_offset)
w0, w1 = max(0, fo - 55), min(nb, fo + 20)                  # the replay window (before)
fp = focus_point(zb, fo)
if a.grip_piece:                                            # the AFTER carry is not frame-aligned with the BEFORE: centre its close-up on its OWN largest-tilt moment
    fo_a = int(dev_a.argmax())
    w0a, w1a = max(0, fo_a - 55), min(na, fo_a + 20)
else:
    fo_a, w0a, w1a = min(na - 1, fo), max(0, w0), min(na, w1)
fa = focus_point(za, min(na - 1, fo_a))


def fixed(az, el, pt, dist):
    c = mujoco.MjvCamera()
    c.type = mujoco.mjtCamera.mjCAMERA_FREE
    c.lookat[:], c.distance, c.azimuth, c.elevation = pt, dist, az, el
    return lambda k: c


def orbit(pt, frames):
    def f(k):
        c = mujoco.MjvCamera()
        c.type = mujoco.mjtCamera.mjCAMERA_FREE
        c.lookat[:], c.distance, c.azimuth, c.elevation = pt, (a.orbit_dist or a.dist), a.az1 + 360.0 * k / frames, a.elev
        return c
    return f


segs = []
segs.append(("A_before", render_seg("A", zb, seq_range(0, nb, 2), "threeq", True), "before_play"))
n_orb = int(a.orbit_s * FPS)
segs.append(("B_orbit", render_seg("B", zb, [(fo, 0.0)] * n_orb, orbit(fp, n_orb), False), "orbit"))
segs.append(("C_replay1", render_seg("C", zb, seq_range(w0, w1, 4), fixed(a.az1, a.elev, fp, a.dist), False), "replay1"))
segs.append(("D_replay2", render_seg("D", zb, seq_range(w0, w1, 4), fixed(a.az2, -10.0, fp, a.dist), False), "replay2"))
segs.append(("E_after", render_seg("E", za, seq_range(0, na, 2), "threeq", True), "after_play"))
segs.append(("F_after_close", render_seg("F", za, seq_range(w0a, w1a, 4), fixed(a.az1, a.elev, fa, a.dist), False), "after_close"))


def result_line(j, before):
    if before and a.before_result:
        return a.before_result, "0xFF6B6B"
    if (not before) and a.after_result:
        return a.after_result, "0x7CFC9A"
    if before and j.get("no_monitor") and j.get("fail_dev_mm") is not None:
        return f"Sim abort disabled: move {j['san']} limps on; the sim monitor WOULD have frozen the arm ({j['fail_dev_mm']} mm off path)", "0xFF6B6B"
    if j["ok"]:
        return f"Executed result: move {j['san']} completed", "0x7CFC9A"
    import re
    why = " ".join(re.sub(r"\(.*?\)", "", j["why"]).split()).replace(" at the current pose", "")
    return f"Executed result: move {j['san']} did not complete ('{j['phase']}'): {why[:80]}", "0xFF6B6B"


H = {k: (a.lb if k in ("before_play", "orbit", "replay1", "replay2") else a.la).split("|") + ["", ""] for k in ("before_play", "orbit", "replay1", "replay2", "after_play", "after_close")}
import textwrap
ex = textwrap.wrap(a.explain, 105)[:2]
exy = [940, 978] if len(ex) == 2 else [978]
parts = []
for name, path, kind in segs:
    head, l2, l3 = H[kind][:3]
    before = kind in ("before_play", "orbit", "replay1", "replay2")
    col = "0xFFD166" if before else "0x7CFC9A"
    filt = []
    if kind == "orbit":
        head = a.failure
        l2 = "camera orbits the frozen failure frame"
    if kind in ("replay1", "replay2"):
        head = "REPLAY 0.5x: " + ("close-up" if kind == "replay1" else "second angle")
        l2 = l2 or ""
    if kind == "after_close":
        head = "AFTER, same close-up at its peak-tilt moment, REPLAY 0.5x" if a.grip_piece else "AFTER, same close-up, same moment, REPLAY 0.5x"
    if before and not a.no_stop_banner:
        l3 = "SIM SAFETY STOP DISABLED to show the failure (the real arm keeps its motor-protection stop)"
    filt += [txt(head, 30, 24, 44, col), txt(l2, 30, 84, 32), txt(l3, 30, 128, 26, "0xFFD166" if before else "0xCCCCCC"), txt("Simulation (MuJoCo)", 30, 896, 32)]
    filt += [txt(e, 30, y, 26) for e, y in zip(ex, exy)]
    rl, rc = result_line(jb if before else ja, before)
    filt.append(txt(rl, 30, 1024, 26, rc))
    if a.depth_piece:
        pkv = dev_b.max() if before else dev_a.max()
        filt.append(txt((f"Peak in-carry tilt of the piece (measured on the recorded poses): {1000 * pkv:.1f} deg" if a.grip_piece else f"Deepest the camera box gets INTO a piece (measured on the recorded poses): {max(1000 * pkv, 0):.1f} mm" if a.housing_clear else f"Peak press of the piece's base into the board surface (measured on the recorded poses): {1000 * pkv:.2f} mm"), 30, 840 - (44 if ((before and a.stats) or (not before and a.stats_after)) else 0), 26, "0xFF6B6B" if pkv > (0.0 if a.housing_clear else (0.006 if a.grip_piece else 0.001)) else "0x7CFC9A"))
    else:
      pkv = (jb["fail_dev_mm"] / 1000.0 if jb.get("fail_dev_mm") else dev_b[:trip + 1].max()) if before else dev_a.max()
      filt.append(txt(f"Tool tip vs planned path " + ("when the sim monitor would have fired (measured by the sim)" if before else "over the whole move (commanded-path measure)") + f": {1000 * pkv:.1f} mm", 30, 840 - (44 if ((before and a.stats) or (not before and a.stats_after)) else 0), 26, "0xFF6B6B" if pkv > 0.015 else "0x7CFC9A"))
    if (before and a.stats) or (not before and a.stats_after):
        filt.append(txt(a.stats if before else a.stats_after, 30, 840, 26, "0xFF6B6B" if before else "0x7CFC9A"))
    if kind in ("replay1", "replay2", "after_close"):
        filt.append(txt("REPLAY 0.5x", 1560, 24, 44, "0xFFFFFF"))
    if name.startswith("A") or name.startswith("E"):
        filt.insert(0, f"tpad=stop_mode=clone:stop_duration={a.hold}")
    o = os.path.join(tmp, name + "_t.mp4")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", path, "-vf", ",".join(filt), "-an", "-c:v", "libx264", "-crf", "12", "-preset", "veryfast", "-pix_fmt", "yuv420p", "-r", str(FPS), o], check=True)
    os.remove(path)
    parts.append(o)
card = ",".join([txt(a.title, "(w-text_w)/2", 400, 60 if len(a.title) <= 45 else 44, box=False), txt(a.sub, "(w-text_w)/2", 500, 34, "0xCCCCCC", box=False),
                 txt("Simulation (MuJoCo)  |  real time  |  silent  |  before (physics plays out), failure orbit + replays, then after", "(w-text_w)/2", 600, 28, "0xCCCCCC", box=False)])
cardp = os.path.join(tmp, "card.mp4")
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "lavfi", "-i", "color=c=0x101418:s=1920x1080:r=25:d=3", "-vf", card, "-an", "-c:v", "libx264", "-crf", "12", "-pix_fmt", "yuv420p", cardp], check=True)
Path(os.path.join(tmp, "l.txt")).write_text("".join(f"file '{p}'\n" for p in [cardp] + parts))
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", os.path.join(tmp, "l.txt"), "-an", "-c:v", "libx264", "-crf", "18", "-preset", "slow", "-pix_fmt", "yuv420p", "-r", "25", "-movflags", "+faststart", a.out], check=True)
r = subprocess.run(["ffmpeg", "-v", "error", "-i", a.out, "-f", "null", "-"], capture_output=True, text=True)
assert not r.stderr.strip(), "output does not decode cleanly: " + r.stderr[:300]
print("wrote", a.out, "fail_frame", ff, "orbit frame", fo, "replay", w0, w1)
shutil.rmtree(tmp, ignore_errors=True)
