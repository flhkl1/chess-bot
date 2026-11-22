"""Steel spring pin (M5 bolt through the printed boss), #136: bearing stress of the boss at the hole, ear/boss shear-out, creep of PLA at the permanent rest-pose load, and the steel bolt itself.
Model: the bolt is rigid; the spring force F acts at the hook (y = -18.3) on the shank, a lever `a0` beyond the boss's outer face; the boss (length L along the bolt) reacts it as a couple:
contact length c at each end of the hole, span s = L - c, R_outer = F (1 + a/s), R_inner = F a / s with a = a0 + c/2.  Bearing stress = R / (d c).  Creep: PLA 1-year creep fraction f(T) x the across-layer strength
17.5 MPa (conservative: bearing is compression, which is stronger); transient: 35 MPa (Bambu data sheet, z) with no creep knock-down for the short 36.7 N hard-stop event.
  python tools/spring_pin_check.py"""
import math
D, C = 5.3, 2.0                                             # hole diameter, contact length at each end (mm)
F_CASES = {"parked, rest pose (permanent)": 10.5, "working peak (hours)": 27.5, "hard stop (seconds)": 36.7, "ear rating": 40.0}
ANCH = {"arm ear + collar (y -16 .. -6.5)": dict(L=9.5, a0=18.3 - 16.0, edge=4.35), "base tip + collar (y -16 .. +11)": dict(L=27.0, a0=18.3 - 16.0, edge=5.35)}
FT = {23: 0.35, 38: 0.24, 45: 0.20}                         # creep fractions (materials_study.py; shape between the anchors is an estimate)
SIG_Z, SIG_Z_CREEP_HOURS = 17.5, 0.55                       # MPa across layers (35 x 50 % knock-down); hours-long loads: 0.55 of the short-term value (estimate)
out = []
for an, g in ANCH.items():
    s = g["L"] - C; a = g["a0"] + C / 2
    for fn, F in F_CASES.items():
        Ro = F * (1 + a / s); Ri = F * a / s; sig = Ro / (D * C); tau = Ro / (2 * g["edge"] * C)
        if fn.startswith("parked"):
            sf = {T: round(SIG_Z * f / sig, 1) for T, f in FT.items()}
        elif fn.startswith("working"):
            sf = {T: round(SIG_Z * SIG_Z_CREEP_HOURS / sig, 1) for T in FT}
        else:
            sf = {T: round(35.0 / sig, 1) for T in FT}
        out.append((an, fn, F, round(Ro, 1), round(sig, 2), round(tau, 2), sf))
        print(f"{an:34s} {fn:30s} F {F:5.1f} N  outer reaction {Ro:5.1f} N  bearing {sig:5.2f} MPa  shear-out {tau:4.2f} MPa  SF at 23/38/45 C: {sf[23]} / {sf[38]} / {sf[45]}")
# steel: M5 8.8 bolt (stress area 14.2 mm2, shear 400 MPa allowable-ish 0.6 x 640), cantilever at the hook lever a0 beyond the boss: M = F a0, W = pi d^3 / 32 on the 5 mm shank
for fn, F in F_CASES.items():
    M = F * 2.3; sig = M / (math.pi * 5.0 ** 3 / 32); print(f"steel M5 shank bending, {fn:30s}: {sig:5.2f} MPa (yield 640)  SF {640 / sig:6.0f}")
print("hook on the shank: hook ID 9.6 mm over a 5 mm shank (play 4.6 mm); retained by a DIN 9021 washer OD 15 (hook OD 12): cannot slip off.")
