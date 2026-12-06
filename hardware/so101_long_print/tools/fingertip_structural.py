"""Hand calculation (beam model on the real trimmed cross-sections) of the slim fingertips: stress and deflection at servo stall and at the
recommended torque cap, stock vs slim, per material, plus the grip force needed to hold the heaviest piece.
  python -I tools/fingertip_structural.py        -> prints the tables, writes tools/fingertip_structural.json
Model: each jaw is a cantilever from s = S_ROOT (where the stock housing begins) to the tip; the pad force F (normal to the pad face,
along the closing axis) acts at s = S_PAD from the tip; M(s) = F (s - S_PAD); section properties (area, second moment about the axis
perpendicular to the load, extreme fibre) come from planar sections of the exact meshes every 1 mm; stress = M c / I on the tension
(pad side) fibre; deflection by the unit-load method.  Both jaws print in the stock orientation (closing axis up): the layers are
parallel to the jaw axis, so the bending stress runs ALONG the layers (in-plane strength) and only the transverse shear 1.5 F / A loads
the layer interfaces (checked against 9 MPa = 18 MPa x the 50 % knock-down of docs/STRUCTURAL_VERIFICATION.md).
Operating cap: LeRobot's SO follower sets Max_Torque_Limit 500/1000 (50 %), Protection_Current 250 (50 %), Overload_Torque 25 % on every motor
(lerobot/robots/so_follower/so_follower.py), so the gripper cannot exceed 1.47 N m in normal use; stall (2.94 N m) is the fault case.
"""
import json, pathlib, sys
import numpy as np, trimesh
from shapely.geometry import Polygon
from shapely.ops import unary_union

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fingertips as F

TAU_STALL = 2.94                 # N m, STS3215 12 V stall (forcerange in src/robot/arms/so101_long.xml; actuator limit there is 3.35)
R_ARM = 76.0                     # mm, jaw pivot (x 20.2, z -23.4) to the pad contact at the TCP height (x about 6, z -98.1)
S_PAD = 8.0                      # mm from the tip: centre of the pad contact (TCP is 6.2 mm above the tip bottom)
S_ROOT = 70.0                    # mm: the trim ends at 58, stock housing beyond: take the root there (conservative: stock is stiffer)
MATS = json.load(open(HERE.parents[2] / "results/structural/materials/materials_table.json"))
MAT = {k.split("_")[0]: v for k, v in MATS.items() if k.endswith("_TDS")}
G = 9.81


def sections(m, long_axis, tip_sign, tip_at, wide_axis, ss):
    out = []
    for s in ss:
        v = tip_at - tip_sign * (s + 0.3)
        o = [0, 0, 0]; n = [0, 0, 0]; o[long_axis] = v; n[long_axis] = 1
        sec = m.section(plane_origin=o, plane_normal=n)
        polys = []
        for e in sec.discrete:
            p = Polygon(e[:, [0, wide_axis]])
            if p.is_valid and p.area > 0.05: polys.append(Polygon(p.exterior))     # exterior only: ignore the zero-thickness slits
        u = unary_union(polys)
        poly = u if u.geom_type == "Polygon" else max(u.geoms, key=lambda g: g.area)
        A = poly.area; xc = poly.centroid.x
        x, y = np.asarray(poly.exterior.coords).T
        xs, ys = x - xc, y
        # int x^2 dA of a simple polygon (shoelace form), about the vertical line through the centroid
        Ixx = abs(np.sum((xs[:-1] ** 2 + xs[:-1] * xs[1:] + xs[1:] ** 2) * (xs[:-1] * ys[1:] - xs[1:] * ys[:-1])) / 12.0)
        out.append(dict(s=s, A=A, xc=xc, I=Ixx, xmin=poly.bounds[0] - xc, xmax=poly.bounds[2] - xc, w=poly.bounds[3] - poly.bounds[1]))
    return out


def analyse(sec, inner_sign, F_N, E, sy):
    """sec: list of section dicts; returns peak stress, where, tip deflection (mm)"""
    s = np.array([r["s"] for r in sec]); I = np.array([r["I"] for r in sec])
    # pad (tension) fibre distance: the pad side is +x for the fixed jaw (inner_sign +1), -x for the moving jaw
    c = np.array([r["xmax"] if inner_sign > 0 else -r["xmin"] for r in sec])
    M = np.where(s > S_PAD, F_N * (s - S_PAD), 0.0)          # N mm
    sig = M * c / I                                          # MPa (N/mm2)
    k = (s >= S_PAD) & (s <= S_ROOT)
    i = np.argmax(np.where(k, sig, 0))
    m = np.where(s > S_PAD, s - S_PAD, 0.0)
    delta = np.trapezoid(np.where(k, M * m / (E * I), 0), s)
    tau = 1.5 * F_N / np.array([r["A"] for r in sec])
    return dict(sigma_max=float(sig[i]), at_s=float(s[i]), delta_mm=float(delta), tau_max=float(tau[(s >= S_PAD) & (s <= S_ROOT)].max()),
                SF=float(sy / sig[i]) if sig[i] > 0 else None)


def main():
    fol = trimesh.load(F.UP / "Wrist_Roll_Follower_SO101.stl", force="mesh"); mov = trimesh.load(F.UP / "Moving_Jaw_SO101.stl", force="mesh")
    fn, _ = F.trim(fol, 2, +1, fol.bounds[1][2], +1, 1); mn, _ = F.trim(mov, 1, -1, mov.bounds[0][1], -1, 2)
    ss = np.arange(0.0, S_ROOT + 0.5, 1.0)
    jaws = {"fixed_stock": (fol, 2, +1, +1, 1), "fixed_slim": (fn, 2, +1, +1, 1), "moving_stock": (mov, 1, -1, -1, 2), "moving_slim": (mn, 1, -1, -1, 2)}
    secs = {}
    for k, (m, la, ts, isg, wa) in jaws.items():
        secs[k] = sections(m, la, ts, m.bounds[1][la] if ts > 0 else m.bounds[0][la], wa, ss)
    res = {"inputs": dict(TAU_STALL=TAU_STALL, R_ARM=R_ARM, F_stall_N=TAU_STALL / (R_ARM / 1000), S_PAD=S_PAD, S_ROOT=S_ROOT)}
    F_stall = TAU_STALL / (R_ARM / 1000)
    cases = {"stall (2.94 N m)": F_stall, "LeRobot cap 50% (1.47 N m)": 0.5 * F_stall, "design grip 3 N": 3.0}
    res["F_cases_N"] = cases
    res["thickness_mm"] = {k: {f"s={s}": round(secs[k][s]["xmax"] - secs[k][s]["xmin"], 1) for s in (0, 5, 10, 20, 30, 45, 58)} for k in secs}
    res["width_mm"] = {k: {f"s={s}": round(secs[k][s]["w"], 1) for s in (0, 5, 10, 20, 30, 45, 58)} for k in secs}
    res["stress"] = {}
    for mat, p in MAT.items():
        for cname, Fn in cases.items():
            for k, (m, la, ts, isg, wa) in jaws.items():
                r = analyse(secs[k], isg, Fn, p["E_xy"], p["sy_xy"])
                r["SF_interlayer_shear"] = 9.0 / r["tau_max"]       # 18 MPa across layers x 50 % knock-down (docs/STRUCTURAL_VERIFICATION.md); the closing load is the transverse shear
                res["stress"].setdefault(mat, {}).setdefault(cname, {})[k] = dict(inplane=r)
    # holding force
    prof = json.load(open(HERE / "fingertip_piece_profiles.json"))
    mmax = max(v["mass_g"] for n, d in prof.items() if not n.startswith("_") for v in d["pieces"].values())
    hold = {}
    for mu_name, mu in (("bare PETG/PLA on lacquered wood or plastic, mu 0.3", 0.3), ("TPU or rubber pad, mu 0.8", 0.8)):
        for a in (0.0, 5.0):
            N = 2.0 * (mmax / 1000) * (G + a) / (2 * mu)        # SF 2, two pads
            hold[f"{mu_name}; a={a} m/s2"] = dict(N_per_pad=N, torque_Nm=N * R_ARM / 1000, frac_of_stall=N * R_ARM / 1000 / TAU_STALL)
    res["holding"] = dict(heaviest_piece_g=mmax, cases=hold)
    json.dump(res, open(HERE / "fingertip_structural.json", "w"), indent=1)
    return res


if __name__ == "__main__":
    r = main()
    print("F_stall", round(r["inputs"]["F_stall_N"], 1), "N")
    print("thickness", json.dumps(r["thickness_mm"])); print("width", json.dumps(r["width_mm"]))
    for mat in r["stress"]:
        for c in r["stress"][mat]:
            for k, v in r["stress"][mat][c].items():
                a = v["inplane"]
                print(f"{mat:5s} {c:28s} {k:13s} sigma {a['sigma_max']:6.1f} MPa @s={a['at_s']:.0f} SF_bend {a['SF']:.2f} tau {a['tau_max']:.2f} SF_shear {a['SF_interlayer_shear']:.1f} defl {a['delta_mm']:.2f} mm")
    print(json.dumps(r["holding"], indent=1))
