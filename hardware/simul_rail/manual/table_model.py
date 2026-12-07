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

# ---- merged plan (other assistant's 7/16 OSB + 92-1/4 in 2x4 frame, NAILED) + our rail needs ----
print("\\n--- nailed frame (10d common, 2 nails per face, 40 mm lever; slip 1 N/um per nail ASSUMED) ---")
kj = 2*1.0e6*0.02**2          # N.m/rad per nailed face
h = 0.75
EIw = E*4.07e5; EIs = E*2.2e6          # N.mm2 weak / strong axis of a leg
def sway(legs_corner, legs_mid, braces_y, braces_x):
    kx = (legs_corner*kj + legs_mid*kj)/h**2/1000                      # N/mm: each leg has one nailed face per direction
    ky = (legs_corner*kj + legs_mid*kj)/h**2/1000
    if braces_y: ky = max(ky, braces_y*3*EIw/(h*1000)**3)              # braced joint rigid: leg is a cantilever (weak axis across the width)
    if braces_x: kx = max(kx, braces_x*3*EIs/(h*1000)**3)
    return kx, ky
mass = lambda boards: 20.0 + boards*4.2                                   # OSB 20 kg (ASSUMED), 92-1/4 in 2x4 about 4.2 kg
for name, lc, lm, by, bx, boards in (("their plan: 6 legs, no braces, no stringers", 4, 2, 0, 0, 6), ("merge: 4 legs, no braces, 2 stringer lines (8 boards)", 4, 0, 0, 0, 8),
                                       ("merge + 4 braces to the end joists (8 boards)", 4, 0, 4, 0, 8), ("merge + 8 braces, both directions (9 boards)", 4, 0, 4, 4, 9)):
    kx, ky = sway(lc, lm, by, bx); m = mass(boards)
    print(f"{name}: mass {m:.0f} kg; sway along the length {kx:.1f} N/mm = {50/kx:.1f} mm at 50 N ({math.sqrt(kx*1000/m)/(2*math.pi):.1f} Hz); across {ky:.1f} N/mm = {50/ky:.1f} mm ({math.sqrt(ky*1000/m)/(2*math.pi):.1f} Hz)")
print("\\n--- platform roll K with this table (EMT truck 0.53 N/um, plank 9,200, lever 0.041 m, 4 trucks) ---")
def Kroll(k_support_um):
    kt = 1/(1/0.53+1/k_support_um); Kt = 4*kt*1e6*0.041**2; Kp = 9193.0; return Kt, 1/(1/Kt+1/Kp)
sag = 0.011                                                       # mm/N, bare OSB plate between joists/rails (the other plan's estimate; plate formula 0.0116 P a^2/D gives 0.016)
for name, ks in (("bare OSB (0.011 mm/N)", 1/(sag*1000)), ("bare OSB (plate formula 0.016 mm/N)", 1/(0.016*1000)), ("2x4 stringers on edge, span 806 mm, ends nailed (2 nails, 1 N/um each)", 1/(1/(48*E*2.2e6/806**3/1000)+0.25)), ("same, ends on screws/glue (stiff ends)", 48*E*2.2e6/806**3/1000)):
    Kt, K = Kroll(ks); print(f"{name}: support {ks:.2f} N/um -> trucks {Kt:,.0f}, with plank {K:,.0f} N.m/rad")
print("infinitely stiff table (D alone): trucks", f"{Kroll(1e6)[0]:,.0f}", "with plank", f"{Kroll(1e6)[1]:,.0f}")
