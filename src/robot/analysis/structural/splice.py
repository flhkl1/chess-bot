"""Hand analysis of the two-piece (bolted, keyed) long links from the print kit's branch print-kit-split (tools/split_spec.json).

Splice per rail (2 rails per link): butt cut at x_c, a tenon (upper: 14 long x 12 wide x 8 high, forearm 4 wide) in a mortise (0.15 mm clearance), two fish plates
(one per thickness face, 96 x rail width x 5 mm, inset flush in 5 mm pockets), 4 x M3x20 (hole 3.4, nyloc nut in a hex pocket in the 14 mm core) per rail.
The 0.15-0.2 mm gaps cannot be resolved by the 1.5 mm FE meshes (they would be bonded), so the splice is checked here with explicit load-path hand
calculations on the section forces at the cut (hand beams validated against the FE rails) and the global effect (stiffness, TCP) is integrated on the beam.

Load path: M_y (motion plane) is a couple in the two plates of a rail (lever d = 24 - 5 = 19 mm); axial force and the lateral moment M_z (rail-to-rail couple over the rail spacing s)
add to the plate force; the vertical shear goes through the tenon (bearing/shear) and the bolts. Each plate force enters/leaves the cut through 2 bolts per side."""
from __future__ import annotations

import json
import math
import sys

import numpy as np

import handcalc as HC
from common import MAT, RESULTS, STALL_NMM, ext_of, ext_tag, parse_ext
from run_fe import wrench_cases

SPEC = {  # from split_spec.json (print-kit-split)
    "upper": dict(x_cut_from_horn=None, rail_w=16.0, rail_spacing=34.0, tenon_w=12.0, tenon_h=8.0, tenon_l=14.0, plate_t=5.0, depth=24.5, core=14.0, bolts_per_side=2),
    "fore": dict(x_cut_from_horn=140.4, rail_w=10.0, rail_spacing=42.5, tenon_w=4.0, tenon_h=8.0, tenon_l=14.0, plate_t=5.0, depth=24.0, core=14.0, bolts_per_side=2),
}
BOLT_D = 3.0; HOLE_D = 3.4; CLEAR = 0.2
PLA = MAT["PLA"]
MU = 0.25                                         # PLA-on-PLA printed surfaces (0.25-0.5 typical): conservative
PRELOAD_TORQUE = 0.25                             # N.m on M3 with a washer; K = 0.2
CREEP_LOSS = 0.5                                  # preload lost to PLA creep/relaxation (weeks)


def splice_demands(link, ext, w, tab, x_cut):
    b = HC.beam(link, ext_of(link, ext), w, tab=tab); a = b["_arr"]
    k = int(np.argmin(np.abs(a["x"] - x_cut)))
    return dict(My=abs(a["My"][k]), Mz=abs(a["Mz"][k]), Vz=abs(a["Vz"][k]), Vy=abs(a["Vy"][k]), N=abs(a["N"][k]))


def checks(link, dem):
    s = SPEC[link]; d = s["depth"] - s["plate_t"]              # plate lever: centre-to-centre of the two plates
    M_r = dem["My"] / 2; N_r = dem["N"] / 2 + dem["Mz"] / s["rail_spacing"]               # per rail
    T = M_r / d + N_r / 2                                       # force in the more loaded plate
    Fb = T / s["bolts_per_side"]                                # per bolt (single shear plate/core)
    sig_plate = T / ((s["rail_w"] - HOLE_D) * s["plate_t"])    # net-section tension
    brg_plate = Fb / (BOLT_D * s["plate_t"]); brg_core = Fb / (BOLT_D * s["core"] / 2)
    tau_tenon = dem["Vz"] / 2 / (s["tenon_w"] * s["tenon_h"] * 0.5)                         # tenon shear (half the section effective, 45 deg V underside)
    clamp = PRELOAD_TORQUE / (0.2 * 0.003)
    grip = MU * clamp * s["bolts_per_side"]                     # friction capacity of one plate/core interface (one side of the cut)
    grip_creep = grip * (1 - CREEP_LOSS)
    return dict(plate_force_N=T, bolt_shear_N=Fb, plate_net_tension_MPa=sig_plate, SF_plate=PLA["sy_xy"] / sig_plate, bearing_plate_MPa=brg_plate, bearing_core_MPa=brg_core,
                SF_bearing=PLA["sy_xy"] / max(brg_plate, brg_core), tenon_shear_MPa=tau_tenon, SF_tenon_shear=0.6 * PLA["sy_xy"] * 0.5 / max(tau_tenon, 1e-9),
                M3_shear_SF=400.0 * math.pi * 1.5 ** 2 / Fb, grip_capacity_N=grip, grip_after_creep_N=grip_creep, SF_slip=grip / T, SF_slip_after_creep=grip_creep / T)


def stiffness_effect(link, ext, w, tab, x_cut, half_len=48.0):
    """Extra tip rotation / deflection when the 96 mm splice zone has only the plates (core cut) in bending: plates 2 x (W x 5) at lever 19 mm per rail."""
    s = SPEC[link]; b = HC.beam(link, ext_of(link, ext), w, tab=tab); a = b["_arr"]; E = PLA["E_xy"]
    I_pl = 2 * 2 * (s["rail_w"] * s["plate_t"]) * (s["depth"] / 2 - s["plate_t"] / 2) ** 2 * 0.85          # 2 rails x 2 plates, 85% shell-density stiffness
    sel = np.abs(a["x"] - x_cut) <= half_len
    Iy = a["Iy"].copy(); Ieff = np.where(sel, np.minimum(Iy, I_pl), Iy)
    th0 = np.cumsum(a["My"] / (E * Iy)) * a["dx"]; th1 = np.cumsum(a["My"] / (E * Ieff)) * a["dx"]
    d0 = np.cumsum(th0) * a["dx"]; d1 = np.cumsum(th1) * a["dx"]
    return dict(I_plates_mm4=I_pl, I_link_at_cut_mm4=float(np.interp(x_cut, a["x"], Iy)), d_rot_mrad=float(1e3 * (th1[-1] - th0[-1])), d_tip_mm=float(d1[-1] - d0[-1]))


DOWEL_D = 3.0
def bearing_splice(link, dem):
    """Bearing-type splice (print-kit-fixes): 3 mm hardened dowels, reamed to zero slop, 4 per rail (+-30, +-46 mm from the cut), through plate + core + plate; the M3 clamp bolts carry no shear.
    Plate force T as before; each plate side is held by 2 dowels. Slip is replaced by the elastic bearing embedment of PLA (K ~ 0.8 E t per dowel side)."""
    s = SPEC[link]; d = s["depth"] - s["plate_t"]
    M_r = dem["My"] / 2; N_r = dem["N"] / 2 + dem["Mz"] / s["rail_spacing"]; T = M_r / d + N_r / 2
    Fd = T / 2
    brg_plate = Fd / (DOWEL_D * s["plate_t"]); brg_core = Fd / (DOWEL_D * s["core"] / 2)
    tau_pin = Fd / (math.pi / 4 * DOWEL_D ** 2)
    K = 0.8 * PLA["E_xy"] * s["plate_t"]                              # N/mm per dowel (bearing stiffness)
    delta = Fd / K; rot = 1e3 * 2 * delta / d
    return dict(plate_force_N=T, dowel_shear_N=Fd, bearing_plate_MPa=brg_plate, bearing_core_MPa=brg_core, SF_bearing=PLA["sy_xy"] / max(brg_plate, brg_core), pin_shear_MPa=tau_pin,
                SF_pin=0.6 * 600.0 / tau_pin, embed_mm=delta, rotation_mrad=rot, tcp_error_mm_at_0p45m=rot * 0.45)


def slip_rotation(link):
    s = SPEC[link]; d = s["depth"] - s["plate_t"]
    return dict(slip_rotation_mrad=1e3 * (2 * CLEAR) / d, tcp_error_at_0p45m_mm=1e3 * (2 * CLEAR) / d * 0.45)


if __name__ == "__main__":
    ext = parse_ext(sys.argv[1]) if len(sys.argv) > 1 else (140.0, 150.0)
    W = wrench_cases(ext); out = {}
    cuts = {"upper": 282.2 - 124.2, "fore": 140.4}
    for link in ("upper", "fore"):
        tab = HC.section_table(link, ext_of(link, ext), 5.0)
        for n, o in W.items():
            dem = splice_demands(link, ext, o[link], tab, cuts[link]); ck = checks(link, dem); st = stiffness_effect(link, ext, o[link], tab, cuts[link])
            out[f"{link}/{n}"] = dict(demand=dem, **ck, stiffness=st, bearing_splice=bearing_splice(link, dem))
        out[f"{link}/slip"] = slip_rotation(link)
        worst = max((k for k in out if k.startswith(link + "/") and "plate_force_N" in out[k]), key=lambda k: out[k]["plate_force_N"])
        print(link, "worst", worst, {k: round(v, 2) for k, v in out[worst].items() if isinstance(v, float)})
        bs = max((out[k]["bearing_splice"] for k in out if k.startswith(link + "/") and "bearing_splice" in out[k]), key=lambda b: b["plate_force_N"])
        print("  bearing splice worst:", {k: round(float(v), 3) for k, v in bs.items()})
    (RESULTS / f"splice_ext{ext_tag(ext)}.json").write_text(json.dumps(out, indent=1, default=float))
