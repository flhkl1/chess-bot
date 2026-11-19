"""Run the on-scene metrology pipeline on saved cases (metrology_render.py) and score it against the ground truth.
CPU only.   python metrology_eval.py OUT.json [--mode colour|oracle] [--outer 3] CASE.pkl.gz ...
Writes OUT.json (one record per case: board errors, per-type errors and sigmas, timings) and the scene_profile.json of each case next to it."""
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import metrology_sim as MS                                    # noqa: E402
from scene_metrology import estimate as E, pieces as PC, profile as PR   # noqa: E402

LETTERS = "KQRBNP"


def gt_arrays(g):
    r = np.array(g["slice_radii_m"]) * 1e3
    dz = g["dz_m"] * 1e3
    zz = np.concatenate([[0.0], (np.arange(len(r)) + 0.5) * dz, [g["height_m"] * 1e3]])
    rr = np.concatenate([[r[0]], r, [r[-1]]])
    return zz, rr


def gt_quantities(g, letter):
    zz, rr = gt_arrays(g)
    h = g["height_m"] * 1e3
    z = np.linspace(0, h, 300)
    r = np.interp(z, zz, rr)
    up = z >= (0.62 if letter in "KQ" else 0.7) * h
    return dict(height=h, base_radius=float(np.interp(2.5, zz, rr)), max_radius=float(r.max()), crown_radius=float(r[up].max()))


def score(info, case):
    gt = case.gt
    bm = info["board"]
    out = dict(set=case.set_name, style=case.style, seed=case.seed, border_gt=case.border_mm, thick_gt=case.thick_mm)
    ct = np.array(gt["corners_mm"]["a1"])
    out["board"] = dict(square_err=bm.square_mm - gt["square_mm"], border_err=None if bm.border_mm is None else bm.border_mm - gt["border_mm"],
                        thickness_err=None if bm.thickness_mm is None else bm.thickness_mm - gt["thick_mm"], z_err=bm.top_surface_z_mm - gt["top_z_mm"],
                        a1_err=float(np.linalg.norm(np.array(bm.corners_mm["a1"]) - ct)), z_two_view_err=(info["board_info"] or {}).get("z_two_view_mm", np.nan) - gt["top_z_mm"])
    out["sep"] = info["sep"]
    fit = info["fit"]
    out["fit"] = dict(params={t: dict(h=float(h), r=[float(x) for x in r]) for t, (h, r) in info["params"].items()}, offsets=info["offsets"].tolist(),
                      shifts=info.get("shifts"), head=fit.head.tolist(), phi=fit.phi.tolist(), z0=float(bm.top_surface_z_mm),
                      pieces=[dict(sq=p.square, letter=p.letter, white=bool(p.white), c0=p.c0.tolist()) for p in info["pieces"]],
                      wrist_types=info.get("wrist_types"))
    out["types"] = {}
    prof = info.get("profile")
    for t in LETTERS:
        if t not in info["params"]:
            continue
        g = gt["set"]["pieces"][t]
        q = gt_quantities(g, t)
        h, r = info["params"][t]
        zs, rs = PC.profile_zr(h, r)
        z = np.arange(0, min(h, q["height"]), 2.0)
        zz, rr = gt_arrays(g)
        e = np.interp(z, zs, rs) - np.interp(z, zz, rr)
        feats = PR._features(np.r_[h, r], t)
        if t == "N":                                   # score the knight ENVELOPE (body + head), like the exported profile
            feats = dict(feats, max_radius=max(feats["max_radius"], float(info["fit"].head[0])), crown_radius=max(feats["crown_radius"], float(info["fit"].head[0])))
        rec = dict(est={k: feats[k] for k in ("height", "base_radius", "max_radius", "crown_radius")}, gt=q,
                   err={k: feats[k] - q[k] for k in ("height", "base_radius", "max_radius", "crown_radius")},
                   profile_rms=float(np.sqrt(np.mean(e ** 2))), profile_max=float(np.abs(e).max()), profile_mean=float(e.mean()))
        if prof:
            p = prof["pieces"][t]
            rec["sigma"] = dict(height=p["height_sigma"] * 1e3, base_radius=p["base_radius_sigma"] * 1e3, max_radius=p["max_radius_sigma"] * 1e3,
                                crown_radius=p.get("crown_radius_sigma", p["max_radius_sigma"]) * 1e3)
            rec["sigma_raw"] = None
        A = info["A"].get(t, {})
        rec["A_height"] = {v: a[0] - q["height"] for v, a in A.items()}
        Bt = info["B"].get(t)
        rec["B_height_err"] = None if Bt is None else Bt["h"] - q["height"]
        out["types"][t] = rec
    kh = gt.get("knight_head")
    if kh and "length_mm" in kh and "N" in info["params"]:
        fit = info["fit"] if False else None
    return out


def knight_score(info, case):
    """Knight head: length / width / z-range error and per-knight heading error (deg, wrapped to +-180)."""
    kh = case.gt.get("knight_head")
    if not kh or "length_mm" not in kh or "N" not in info["params"]:
        return None
    fit = info["fit"]
    h = info["params"]["N"][0]
    yaw = {p["square"]: p["yaw_rad"] for p in case.gt["pieces"].values() if p["letter"] == "N" and p["square"]}
    d = [float(((np.degrees(fit.phi[i] - yaw[fit.pieces[i].square]) + 180) % 360) - 180) for i in fit.types["N"] if fit.pieces[i].square in yaw]
    return dict(length_err=float(fit.head[0] - kh["length_mm"]), half_width_err=float(fit.head[1] - kh["half_width_mm"]), z0_err=float(fit.head[2] - kh["z0_mm"]),
                z1_err=float(min(fit.head[3], h) - kh["z1_mm"]), heading_err_deg=d, gt=kh, est=dict(length=float(fit.head[0]), half_width=float(fit.head[1]), z0=float(fit.head[2]), z1=float(min(fit.head[3], h))))


def main():
    a = sys.argv[1:]
    out_path = Path(a[0])
    mode = a[a.index("--mode") + 1] if "--mode" in a else "colour"
    outer = int(a[a.index("--outer") + 1]) if "--outer" in a else 3
    cal = [float(x) for x in a[a.index("--cal") + 1].split(",")] if "--cal" in a else None       # rot_deg,trans_mm: re-draw the calibration error
    cseed = int(a[a.index("--seed") + 1]) if "--seed" in a else 0
    files = [x for i, x in enumerate(a[1:], 1) if x.endswith(".pkl.gz")]
    recs = []
    for f in files:
        t0 = time.time()
        c = MS.load_case(f)
        orc = c.masks_oracle if mode == "oracle" else None
        if cal is not None:
            rng = np.random.default_rng(777 + cseed + c.seed)
            c.cams_est = {k: MS.perturb_camera(v, rng, cal[0], cal[1]) for k, v in c.cams_true.items()}
            cs = c.gt["corners_mm"]
            for k, ct in c.cams_true.items():
                px = ct.project(np.array([cs[n] for n in ("a1", "h1", "h8", "a8")]), distort=False)
                c.corners_px[k] = px + rng.normal(0, 0.4, px.shape)
        wr = None
        if "--wrist" in a and c.wrist:
            wr = {sq: dict(image=w["image"], cam_est=w["cam_est"]) for sq, w in c.wrist.items()}
        info = E.estimate_scene(c.images, c.cams_est, c.corners_px, c.size, oracle_masks=orc, outer=outer, wrist=wr)
        if "error" in info:
            recs.append(dict(case=Path(f).name, error=info["error"], sep=info.get("sep")))
            continue
        info["profile"] = PR.build_profile(info)
        PR.save(info["profile"], out_path.with_name(out_path.stem + "_" + Path(f).name.replace(".pkl.gz", "") + "_scene_profile.json"))
        rec = score(info, c)
        rec["knight"] = knight_score(info, c)
        rec.update(case=Path(f).name, mode=mode, time_s=time.time() - t0)
        recs.append(rec)
        json.dump(recs, open(out_path, "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))
        print(f"{Path(f).name}: {time.time() - t0:.0f} s", {t: round(r["err"]["height"], 1) for t, r in rec["types"].items()}, flush=True)
    json.dump(recs, open(out_path, "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))


if __name__ == "__main__":
    main()
