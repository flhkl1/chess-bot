"""Clearance of the steel spring-pin hardware (M5 screw, washers, nut, screw tip) against the arm, for a thicker nut than the BOM's DIN 439 thin nut.
Why: if the DIN 439 thin nuts (2.7 mm) do not arrive in time, a regular M5 hex nut (DIN 934, 4.0 mm) or a nylon-insert lock nut (DIN 985, 5.0 mm) is the fallback, with a longer screw
at the upper arm (M5 x 25 instead of M5 x 20; the bracket keeps M5 x 40).  `check_anchor_clearance.py` models only the 2.7 mm nut and only the base pin; this script sweeps the whole hardware.

Geometry: identical to `build_spring_anchors.hardware()` (head r 4.6 x 3.5 on a DIN 9021 washer r 7.5 x 1.2 on the boss face, 5 mm shank, outer washer, nut r 4.6 = hex across corners of s = 8),
except that the nut thickness, the screw length and the hook gap (washer position behind the collar face y = -16: 2.4 mm = hook wire width, 4.6 mm = the modelled worst case) are parameters.
Printed-part features (strut, tip, ear, gusset, collar) come from stl/springs/world/*.stl with the hardware components stripped out.
Pairs (both directions, over shoulder_lift -55..100 deg and elbow_flex -95..95 deg, pan 0):
  base-anchor hardware (fixed on the shoulder bracket)  vs  upper arm + its ear/collar/hardware, forearm, wrist, gripper, jaw
  arm-hook hardware (fixed on the upper arm)            vs  shoulder bracket, lift servo, motor holder, base strut/tip/collar/hardware, forearm, wrist, gripper, jaw
Distances: exact analytic distance from each densely sampled collision-mesh point (spacing <= 0.6 mm; the error is at most about 0.4 mm, always an over-estimate) to each hardware cylinder.
Low-poly collision meshes are not watertight, so 0 means touching or inside.
Nut = the nut cylinder; tip = the part of the shank that protrudes beyond the nut face (uncut screw).  Length budget: under-head length needed = washer 1.2 + boss + gap + washer 1.2 + nut + 0.8 (one pitch past the nut).
usage: check_anchor_nut_fallback.py [--arm src/robot/arms/so101_long.xml] [--step 5] [--out results/spring_pins/anchor_clearance_nut_fallback.txt]"""
import argparse, json, pathlib, sys, time
import numpy as np, trimesh, mujoco

ROOT = pathlib.Path(__file__).resolve().parents[1]
REPO = ROOT.parents[1]
F = json.load(open(ROOT / "tools/spring_frames.json")); AXIS = np.array(F["lift_axis_world_mm"])
ANCH = {"base": dict(xz=(AXIS[0] - 110.0, AXIS[2] + 40.0), y_face=11.0, boss=27.0, body="shoulder", feat="stl/springs/world/base_anchor_features_world.stl"),
        "arm": dict(xz=(AXIS[0] - 25.0, AXIS[2] + 58.0), y_face=-6.5, boss=9.5, body="upper_arm", feat="stl/springs/world/arm_hook_posts_world.stl")}
COLLAR_OUT = -16.0; WASHER_T = 1.2; PITCH = 0.8; HEAD_T, HEAD_R, WASHER_R, SHANK_R, NUT_R = 3.5, 4.6, 7.5, 2.5, 4.6
NUTS = {"DIN439 2.7": 2.7, "DIN934 4.0": 4.0, "DIN985 nylon 5.0": 5.0}
GAPS = (2.4, 4.6)                                   # hook gap behind the collar face: hook wire width .. modelled worst case
CONFIGS = [("baseline DIN439 2.7, M5x40 / M5x20", "DIN439 2.7", {"base": 40, "arm": 20}),
           ("fallback DIN934 4.0, M5x40 / M5x25", "DIN934 4.0", {"base": 40, "arm": 25}),
           ("DIN934 4.0 with M5x20 at the arm (too short)", "DIN934 4.0", {"base": 40, "arm": 20}),
           ("nylon DIN985 5.0, M5x40 / M5x25", "DIN985 nylon 5.0", {"base": 40, "arm": 25})]


def parts(anchor, nut_t, shank, gap):
    """hardware as cylinders (name, y0, y1, r) in the q=0 world frame; head on +y (as built in build_spring_anchors.py)."""
    a = ANCH[anchor]; yf = a["y_face"]; yu = yf + WASHER_T; yw = COLLAR_OUT - gap; yn = yw - WASHER_T - nut_t; ye = yu - shank
    out = [("head washer", yf, yu, WASHER_R), ("head", yu, yu + HEAD_T, HEAD_R), ("shank", ye, yu, SHANK_R), ("outer washer", yw - WASHER_T, yw, WASHER_R), ("nut", yn, yw - WASHER_T, NUT_R)]
    if ye < yn: out.append(("tip", ye, yn, SHANK_R))
    return out, dict(under_head_needed=WASHER_T + a["boss"] + gap + WASHER_T + nut_t + PITCH, shank=shank, past_nut=yn - ye, nut_face_y=yn, tip_y=ye)


def cyl_dist(P, xc, zc, y0, y1, r):
    dr = np.maximum(np.hypot(P[:, 0] - xc, P[:, 2] - zc) - r, 0.0); dy = np.maximum(np.maximum(y0 - P[:, 1], P[:, 1] - y1), 0.0)
    return np.hypot(dr, dy)


def sample(mesh, spacing=0.6, cap=400000):
    n = int(min(max(mesh.area / spacing ** 2, 200), cap)); return trimesh.sample.sample_surface(mesh, n, seed=0)[0]


def feature_samples(anchor):
    """printed features of one anchor (strut/tip/collar/ear/gusset) as a sampled point cloud, hardware components stripped."""
    a = ANCH[anchor]; xc, zc = a["xz"]; comps = trimesh.load(ROOT / a["feat"], force="mesh").split(only_watertight=False); keep, drop = [], 0
    for c in comps:
        ext = c.bounds[1] - c.bounds[0]; cen = c.bounds.mean(0)
        is_hw = abs(cen[0] - xc) < 0.2 and abs(cen[2] - zc) < 0.2 and any(abs(ext[0] - w) < 0.15 for w in (15.0, 9.2, 5.0))
        drop += is_hw; keep.append(c) if not is_hw else None
    assert drop == 5, (anchor, drop, len(comps))
    return np.vstack([sample(c) for c in keep])


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--arm", default=str(REPO / "src/robot/arms/so101_long.xml")); ap.add_argument("--step", type=float, default=5.0)
    ap.add_argument("--out", default=str(ROOT / "results/spring_pins/anchor_clearance_nut_fallback.txt")); ap.add_argument("--trace", default=None, help="CSV of per-pose minimum distances (config, gap, anchor, part, obstacle body) for onset finding"); ap.add_argument("--lift", nargs=2, type=float, default=[-55, 100]); ap.add_argument("--elbow", nargs=2, type=float, default=[-95, 95])
    args = ap.parse_args(); t0 = time.time()
    m = mujoco.MjModel.from_xml_path(args.arm); d = mujoco.MjData(m); jq = lambda n: m.joint(n).qposadr[0]; bname = lambda b: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
    d.qpos[:] = 0; mujoco.mj_forward(m, d)
    Bx = {bname(b): (d.xpos[b].copy() * 1000, d.xmat[b].reshape(3, 3).copy()) for b in range(m.nbody)}      # q=0 body frames (mm)
    loc = {}                                                                                              # body -> (name -> body-local sample points, mm)
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_group[g] != 3 or m.geom_contype[g] == 0: continue
        mid = m.geom_dataid[g]; v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]].reshape(-1, 3); f = m.mesh_face[m.mesh_faceadr[mid]:m.mesh_faceadr[mid] + m.mesh_facenum[mid]]
        w = (v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]) * 1000; P = sample(trimesh.Trimesh(w, f, process=False)); b = bname(m.geom_bodyid[g]); t, R = Bx[b]
        loc.setdefault(b, []).append((P - t) @ R)                                                          # world -> body-local: R^T (p - t)
    obst = {b: np.vstack(v) for b, v in loc.items()}
    for an, a in ANCH.items():                                                                             # printed features ride on their body
        t, R = Bx[a["body"]]; obst[a["body"]] = np.vstack([obst[a["body"]], (feature_samples(an) - t) @ R])
    names = list(obst); print("bodies:", {b: len(p) for b, p in obst.items()}, f"({time.time() - t0:.0f} s)", flush=True)
    # hardware of each anchor (all configs/gaps) is also an obstacle for the OTHER anchor: sample it from its own cylinders
    def hw_points(anchor, nut_t, shank, gap):
        xc, zc = ANCH[anchor]["xz"]; ps = []
        for nm, y0, y1, r in parts(anchor, nut_t, shank, gap)[0]:
            if nm == "shank": continue
            c = trimesh.creation.cylinder(radius=r, height=y1 - y0, sections=48); c.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])); c.apply_translation([xc, (y0 + y1) / 2, zc]); ps.append(sample(c, 0.5))
        return np.vstack(ps)
    trace = []
    lifts = np.arange(args.lift[0], args.lift[1] + 1e-9, args.step); elbows = np.arange(args.elbow[0], args.elbow[1] + 1e-9, args.step)
    keys = [(ci, gap, an) for ci in range(len(CONFIGS)) for gap in GAPS for an in ANCH]; res = {}              # (cfg, gap, anchor) -> {(part, obstacle body or 'other anchor hw'): (dist, lift, elbow)}
    hwo = {k: hw_points(k[2], NUTS[CONFIGS[k[0]][1]], CONFIGS[k[0]][2][k[2]], k[1]) for k in keys}              # world q=0 frame, rides on the anchor's body
    for q1 in lifts:
        for q3 in elbows:
            d.qpos[:] = 0; d.qpos[jq("shoulder_lift")] = np.radians(q1); d.qpos[jq("elbow_flex")] = np.radians(q3); mujoco.mj_forward(m, d)
            Bq = {bname(b): (d.xpos[b].copy() * 1000, d.xmat[b].reshape(3, 3).copy()) for b in range(m.nbody)}
            W = {n: (lambda t, R: (t, R))(*Bq[n]) for n in Bq}; world = {b: obst[b] @ Bq[b][1].T + Bq[b][0] for b in names}
            for an, a in ANCH.items():
                b0 = a["body"]; t0q, R0q = Bq[b0]; t00, R00 = Bx[b0]; xc, zc = a["xz"]; cen_q0 = np.array([xc, -10.0, zc])
                to_q0 = lambda P: (P - t0q) @ R0q @ R00.T + t00                                                # world(q) -> frame of b0 at q=0 (where the hardware cylinders live)
                cen_w = (cen_q0 - t00) @ R00 @ R0q.T + t0q
                pts, tag = [], []
                for b in names:
                    if b == b0: continue
                    sel = np.linalg.norm(world[b] - cen_w, axis=1) < 70.0
                    if sel.any(): pts.append(to_q0(world[b][sel])); tag += [b] * int(sel.sum())
                other = [k for k in ANCH if k != an][0]; ob = ANCH[other]["body"]
                tag = np.array(tag); P = np.vstack(pts) if pts else np.zeros((0, 3))
                for k in keys:
                    if k[2] != an: continue
                    ci, gap, _ = k; _, nutname, screws = CONFIGS[ci]; cyl, _info = parts(an, NUTS[nutname], screws[an], gap); r = res.setdefault(k, {})
                    # the other anchor's hardware (with ITS config/gap = same config, same gap) as an obstacle, placed by the relative motion of its body
                    ok = (ci, gap, other); Ho = hwo[ok]; tq, Rq = Bq[ob]; t0o, R0o = Bx[ob]; Hw = (Ho - t0o) @ R0o @ Rq.T + tq     # world(q)
                    Ho_sel = Hw[np.linalg.norm(Hw - cen_w, axis=1) < 70.0]
                    PP = np.vstack([P, to_q0(Ho_sel)]) if len(Ho_sel) else P; TT = np.concatenate([tag, np.array(["other anchor hw"] * len(Ho_sel))]) if len(Ho_sel) else tag
                    if not len(PP): continue
                    for nm, y0, y1, rad in cyl:
                        if nm == "shank": continue
                        dd = cyl_dist(PP, xc, zc, y0, y1, rad)
                        for b in np.unique(TT):
                            s = TT == b; i = dd[s].min(); kk = (nm, b)
                            if args.trace: trace.append((q1, q3, ci, gap, an, nm, b, round(float(i), 2)))
                            if kk not in r or i < r[kk][0]: r[kk] = (float(i), float(q1), float(q3))
        print(f"lift {q1:5.1f} done ({time.time() - t0:.0f} s)", flush=True)
    lines = [f"arm model {pathlib.Path(args.arm).name}; shoulder_lift {args.lift[0]:g}..{args.lift[1]:g} deg, elbow_flex {args.elbow[0]:g}..{args.elbow[1]:g} deg, step {args.step:g} deg, pan 0.",
             "Minimum distance (mm; 0 = touching or inside; sampled collision meshes, error <= 0.4 mm) from the hardware part to any OTHER part, and where it occurs (lift, elbow).", ""]
    js = {}
    for ci, (cname, nutname, screws) in enumerate(CONFIGS):
        lines.append(f"=== {cname} ===")
        for an in ANCH:
            for gap in GAPS:
                r = res.get((ci, gap, an), {}); cyl, info = parts(an, NUTS[nutname], screws[an], gap)
                lines.append(f"  {an} anchor, hook gap {gap} mm: needs under-head {info['under_head_needed']:.1f} mm, screw {info['shank']} -> shank {info['past_nut'] - 0.0:+.1f} mm past the nut face "
                             f"({info['past_nut'] - PITCH:+.1f} vs the 0.8 mm one-pitch rule: {'OK' if info['past_nut'] >= PITCH - 1e-9 else 'SHORT'})")
                for part in ("nut", "tip", "outer washer", "head", "head washer"):
                    rows = sorted(((v[0], b, v[1], v[2]) for (nm, b), v in r.items() if nm == part))
                    if not rows: continue
                    dm, b, l, e = rows[0]; lines.append(f"      {part:13s} min {dm:6.1f} mm to {b:16s} at lift {l:5.0f}, elbow {e:5.0f}")
                    js[f"{cname}|{an}|gap{gap}|{part}"] = dict(min_mm=round(dm, 2), to=b, lift=l, elbow=e)
        lines.append("")
    if args.trace: pathlib.Path(args.trace).write_text("lift,elbow,config,gap,anchor,part,obstacle,min_mm\n" + "\n".join(",".join(map(str, r)) for r in trace))
    out = pathlib.Path(args.out); out.parent.mkdir(parents=True, exist_ok=True); out.write_text("\n".join(lines)); out.with_suffix(".json").write_text(json.dumps(js, indent=1)); print("\n".join(lines)); print(f"total {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
