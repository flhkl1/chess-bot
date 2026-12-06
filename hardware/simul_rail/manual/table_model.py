"""Stability numbers for the 4 x 8 ft table (docs/SIMUL_TABLE_BUILD.md). ESTIMATES from textbook formulas; ASSUMED inputs are marked. python3 table_model.py"""
import math
g = 9.81; E = 9000.0                                   # N/mm2, SPF 2x4 along the grain (ASSUMED)
b, h = 38.0, 89.0                                      # 2x4 actual 1.5 x 3.5 in
Iw = h*b**3/12; Is = b*h**3/12                         # weak (leg bends across 38) and strong axis, mm4
stud_kg = 4.4; sheet_kg = 20.0                         # 8 ft SPF 2x4 (ASSUMED); 4 x 8 ft OSB 7/16 or plywood 15/32 (ASSUMED, check the listing)
def table(studs, label, knee):
    m = sheet_kg + studs*stud_kg
    half = 0.59                                         # legs flush with the corners: leg line 1.18 m apart across the width
    tip_roll = m*g*half/(29.0+0.6*4.0*g)               # arm fault torque 29 N.m treated as EXTERNAL + 4 kg arm at 0.6 m reach (23.5 N.m), about the long leg line
    h_leg = 0.75
    kj = 1500.0                                         # N.m/rad, a 2-screw butt joint, ASSUMED (screw slip about 1.5 N/um each, 40 mm lever)
    k_free = 4*(2*kj)/h_leg**2/1000                    # N/mm, 4 legs hanging from screwed corners
    k_ax = 1500.0                                       # N/mm axial of a 14 in knee brace between 2-screw joints (ASSUMED)
    k_knee = 4*(3*E*Iw/(h_leg*1000)**3) if knee else 0  # legs act as cantilevers fixed at the top when a knee brace stiffens the joint (weak axis): N/mm
    k = max(k_free, min(k_knee, 4*k_ax*0.25)) if knee else k_free
    f = math.sqrt(k*1000/m)/(2*math.pi)
    return dict(table=label, studs=studs, mass_kg=round(m), tip_safety=round(tip_roll, 1), sway_stiffness_N_per_mm=round(k, 1), sway_hz=round(f, 1), sway_mm_at_50N=round(50/k, 2))
for r in (table(9, "M: 9 studs, 4 knee braces", True), table(9, "M without braces", False), table(12, "B: 12 studs, lower stretchers + knee braces", True)): print(r)
# platform mass on rails, arm loads on the frame
print("stringers on 24 in cross rails: 2x4 on edge, span 610 mm, 354 N (29 N.m over 82 mm): deflection", round(354*610**3/(48*E*Is), 3), "mm; roll stiffness of the two stringers", round(29/(2*354*610**3/(48*E*Is)/82)/1000), "x 10^3 N.m/rad (table alone)")
# layout, per side, mm
half = 48*25.4/2
for name, depth in (("20 in tournament / roll-up board (508 mm, ~1 in borders)", 508.0), ("2 ft board, 3 in borders, as sold (610 mm)", 609.6), ("2 ft board, near border trimmed from 76 to 25 mm", 558.6)):
    print(f"{name}: rail line to board edge 75, board depth {depth:.0f}, margin at the outer edge {half-75-depth:+.1f} mm (table half width {half:.1f})")
