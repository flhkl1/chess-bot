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

# ======================================================================================================================================
# 10 ft table (3048 x 1219 top, frame FLUSH with the top), re-run with its own inputs, not scaled by hand (agent "table", 2026-12-08).
# Members and positions come from docs/simul_build/src/table_layout.py (guide section 2). ESTIMATES; every ASSUMED input is marked.
print("\n=== 10 ft table, own inputs ===")
import numpy as np
IN = 0.0254
T10 = dict(
    rail_len_in=120.0, joists=9, joist_in=44.75, blocks_in=12*14.25 + 4*9.75, legs=6, leg_in=29.5, braces=10, brace_in=15.0, sisters_in=42.0,   # lumber as built
    kg_per_in=4.2/92.25,                                    # 2x4 SPF, same ASSUMED 4.2 kg per 92-1/4 in board as above
    osb_kg=20.0*120*48/(96*48),                             # 7/16 OSB, same ASSUMED 20 kg per 4x8 sheet, 120 x 48 in of it (the two strips come from sheet 2)
    tubes_kg=2*3.05*0.59,                                   # 2 x 10 ft EMT, 0.59 kg/m (OD 23.4, wall 1.07, steel: derived)
    platform_arm_kg=8.0,                                    # platform, 4 trucks, servo, arm, cameras: ASSUMED
    boards_kg=16.0,                                         # 8 chess boards + pieces on the top: ASSUMED (S7 left them out)
    leg_x_corner_in=14.5, leg_x_mid_in=62.5,                # leg centres along x (corner legs 12-3/4 to 16-1/4 in from the end; mid leg beside the middle joist)
    leg_y_in=21.6, leg_h_m=0.75,                            # leg line half width; the model's own 0.75 m leg height below the frame
)
lum = T10["rail_len_in"]*2 + T10["joists"]*T10["joist_in"] + T10["blocks_in"] + T10["legs"]*T10["leg_in"] + T10["braces"]*T10["brace_in"] + T10["sisters_in"]
m_table = lum*T10["kg_per_in"] + T10["osb_kg"] + T10["tubes_kg"]
m_dyn = m_table + T10["platform_arm_kg"]; m_full = m_dyn + T10["boards_kg"]
print(f"inputs: lumber {lum:.0f} in = {lum*T10['kg_per_in']:.1f} kg, OSB {T10['osb_kg']:.1f} kg, tubes {T10['tubes_kg']:.1f} kg -> table {m_table:.0f} kg; with platform+arm {m_dyn:.0f} kg; with boards and pieces {m_full:.0f} kg")
kx, ky = sway(4, 2, 6, 4)                                    # 4 corner + 2 mid legs; 6 across braces (4 corner + 2 middle legs) + 4 along braces (corner legs)
for lab, m in (("bare + platform", m_dyn), ("with boards", m_full)):
    print(f"sway {lab} ({m:.0f} kg): along {kx:.0f} N/mm = {50/kx:.2f} mm at 50 N, {math.sqrt(kx*1000/m)/(2*math.pi):.1f} Hz; across {ky:.0f} N/mm = {50/ky:.2f} mm at 50 N, {math.sqrt(ky*1000/m)/(2*math.pi):.1f} Hz")
kx0, ky0 = sway(4, 2, 4, 0)
# SOFT-JOINT BOUND (audit 1, M4). sway() above treats every braced leg as a cantilever whose top is perfectly rigid (brace and its nails infinitely stiff).
# Bound with the brace's own joints: axial spring of the brace = 1/(L/EA + slip), slip from 4 nails at the rail end + 2 toe fasteners at the leg end, 1 N/um each (ASSUMED),
# acting at lever `a` from the leg/rail corner; it gives the top of the leg a rotational spring k_th = k_ax a^2 in series with the leg's own bending.
# NOT modelled: the OSB diaphragm (stiffens), nail crushing and gaps at the brace ends (soften), the rail/joist joints, friction at the feet, the splices.
def sway_soft(legs_braced_y, legs_braced_x, n_low=2, n_up=4, a_m=0.18, slip_um_per_n=1.0):
    L_mm, A = 381.0, 1.5*3.5*25.4**2
    comp = L_mm/(E*A) + (1.0/n_up + 1.0/n_low)*slip_um_per_n*1e-3        # mm/N, brace + both joints in series
    k_th = (1.0/comp)*1000.0*a_m**2                                      # N.m/rad (k_ax in N/m times lever^2)
    ky_leg = 1.0/(((h**3)/(3*EIw*1e-6)) + h**2/k_th)/1000.0                # N/mm per braced leg (weak axis across)
    kx_leg = 1.0/(((h**3)/(3*EIs*1e-6)) + h**2/k_th)/1000.0                # strong axis along
    return legs_braced_x*kx_leg, legs_braced_y*ky_leg, k_th
kxs, kys, kth = sway_soft(6, 4)
print(f"  SOFT-JOINT BOUND (brace joints 1 N/um per fastener, 2 toe at the leg end, 4 nails at the rail end; k_theta {kth:,.0f} N.m/rad; the diaphragm and gaps are NOT modelled): along {kxs:.0f} N/mm = {50/kxs:.2f} mm at 50 N; across {kys:.0f} N/mm = {50/kys:.2f} mm at 50 N (rigid-joint figures above: {50/kx:.2f} and {50/ky:.2f} mm)")
for n_low, n_up, lab in ((1, 2, "half the fasteners (1 toe, 2 nails)"), (1, 1, "one fastener at each end")):
    kxs2, kys2, _ = sway_soft(6, 4, n_low, n_up)
    print(f"  soft bound, {lab}: along {50/kxs2:.2f} mm, across {50/kys2:.2f} mm at 50 N")
print(f"  without the 4 along braces: along {kx0:.1f} N/mm = {50/kx0:.1f} mm at 50 N")
# tipping: about the long leg line (legs at +-21.6 in), and about the end leg line; the fault torque 29 N.m is treated as external, 4 kg arm at 0.6 m (as the 8 ft model)
M_over = 29.0 + 0.6*4.0*g
for lab, m in (("bare + platform", m_dyn), ("with boards", m_full)):
    side = m*g*T10["leg_y_in"]*IN/M_over
    endl = m*g*(1.524 - T10["leg_x_corner_in"]*IN)/ (M_over + 10*g*(T10["leg_x_corner_in"]*IN - 0.20))       # arm + platform 10 kg at x = 0.2 m, outside the end leg line
    print(f"tip safety ({lab}): about the long leg line {side:.1f}, about the end leg line {endl:.1f}")
# rail sag: Euler beam on the legs, EI = E x strong axis of a 2x4 (one rail), weight of the whole table shared by the 2 rails, uniform
def beam_sag(supports_m, L=3.048, w_per_m=0.0, P=None, n=240, hinge=None, k_theta=None):
    """Euler beam on point supports (m), mm of sag, positive down. hinge = x (m) of a moment release (a spliced rail with no moment capacity: the WORST case; the nailed sister board
    gives some, so the truth is between the continuous and the hinged result)."""
    EI = E*Is*1e-6                                          # N.m2 (E in N/mm2, Is in mm4)
    nn = n + 1; h = L/n; ih = None if hinge is None else int(round(hinge/h)); nd = 2*nn + (0 if ih is None else 1)
    K = np.zeros((nd, nd)); F = np.zeros(nd)
    def rot(node, side):                                    # dof of the rotation at `node` as seen from the left (side 0) or right (side 1) element
        return 2*nn if (ih is not None and node == ih and side == 1) else 2*node + 1
    for e in range(n):
        k = EI/h**3*np.array([[12, 6*h, -12, 6*h], [6*h, 4*h*h, -6*h, 2*h*h], [-12, -6*h, 12, -6*h], [6*h, 2*h*h, -6*h, 4*h*h]])
        d = [2*e, rot(e, 1), 2*e+2, rot(e+1, 0)]; K[np.ix_(d, d)] += k
        q = w_per_m; F[d[0]] += q*h/2; F[d[1]] += q*h*h/12; F[d[2]] += q*h/2; F[d[3]] += -q*h*h/12
    if P: F[2*int(round(P[0]/h))] += P[1]
    if ih is not None and k_theta:                         # semi-rigid splice: a rotational spring (N.m/rad) between the two sides
        dl, dr = 2*ih + 1, 2*nn; K[dl, dl] += k_theta; K[dr, dr] += k_theta; K[dl, dr] -= k_theta; K[dr, dl] -= k_theta
    fixed = [2*int(round(s/h)) for s in supports_m]; free = [i for i in range(nd) if i not in fixed]
    u = np.zeros(nd); u[free] = np.linalg.solve(K[np.ix_(free, free)], F[free]); return u[0:2*nn:2]*1000     # mm, positive = down
w_rail = m_full*g/2/3.048                                       # N/m per rail, everything on the table
xs = np.linspace(0, 3.048, 241)
for lab, sup in (("with the 2 mid legs", [T10["leg_x_corner_in"]*IN, T10["leg_x_mid_in"]*IN, 3.048 - T10["leg_x_corner_in"]*IN]), ("WITHOUT mid legs", [T10["leg_x_corner_in"]*IN, 3.048 - T10["leg_x_corner_in"]*IN])):
    s = beam_sag(sup, w_per_m=w_rail); i = int(np.argmax(s)); print(f"rail sag under everything ({m_full:.0f} kg), {lab}: max {s[i]:.2f} mm at x = {xs[i]*1000:.0f}; at mid-length {s[120]:.2f} mm")
    # 100 N on the middle of the top = 50 N on each rail at x = 1.524 m (a joist is there), plus the joist's own bend 100 N at mid-span
    sp = beam_sag(sup, P=(1.524, 50.0)); sp2 = beam_sag(sup, P=(1.0, 50.0))
    joist = 100*(44.75*IN*1000)**3/(48*E*Is)
    print(f"   100 N on the top: at x = 1524 rail {sp[120]:.3f} mm + joist {joist:.3f} mm = {sp[120]+joist:.2f} mm;  at x = 1000 (the worst bay) rail {sp2[int(round(1.0/3.048*240))]:.3f} mm + joist {joist:.3f} = {sp2[int(round(1.0/3.048*240))]+joist:.2f} mm")
d_static = beam_sag([T10["leg_x_corner_in"]*IN, T10["leg_x_mid_in"]*IN, 3.048 - T10["leg_x_corner_in"]*IN], w_per_m=w_rail).max()/1000
print(f"first vertical mode of the rails on 3 legs (0.5/sqrt(static sag), a rough rule): {0.5/math.sqrt(d_static):.0f} Hz")
# platform roll stiffness with the 10 ft table: the stringer blocks span the 14-1/4 in between joists (362 mm), not the 8 ft table's 806 mm
Lb = 14.25*25.4
print("\nplatform roll K, 10 ft table (blocks span %.0f mm):" % Lb)
for name, ks in (("blocks on edge, ends nailed (2 nails, 1 N/um each)", 1/(1/(48*E*2.2e6/Lb**3/1000) + 0.25)), ("blocks on screws/glue (stiff ends)", 48*E*2.2e6/Lb**3/1000)):
    Kt, K = Kroll(ks); print(f"  {name}: support {ks:.1f} N/um -> trucks {Kt:,.0f}, with plank {K:,.0f} N.m/rad")
# ---- the end cantilever (legs 14-1/2 in in from each end: x = 0.368 m): a person on the end edge, bounce where the stops take the carriage's crash load, racking (main's request 12-08)
print("\n--- end cantilever (leg centre 0.368 m from the end) ---")
xl = T10["leg_x_corner_in"]*IN
for lab, F_person in (("person leaning on an end edge, 400 N", 400.0), ("person sitting or standing on an end edge, 1000 N", 1000.0)):
    tip = xl*0 + F_person*xl                               # N.m about the end leg line, load at the very end (worst)
    safe = m_full*g*(1.524 - xl)/tip
    print(f"{lab}: overturning about the end leg line {tip:.0f} N.m against {m_full*g*(1.524-xl):.0f} N.m restoring (all of the table's weight on the far side): safety {safe:.1f}")
sup = [xl, T10["leg_x_mid_in"]*IN, 3.048 - xl]
for F in (200.0, 500.0):                                   # total, 2 rails share it
    s = beam_sag(sup, w_per_m=0.0, P=(0.0, F/2))
    print(f"{F:.0f} N down on the very end, shared by the 2 rails: rail tip {s[0]:.2f} mm" + ("  (plus the joist across, +%.2f mm at 1/2 of it)" % (F/2*(44.75*IN*1000)**3/(48*E*Is)) if False else ""))
s1 = beam_sag(sup, P=(0.0, 100.0))[0]                      # 100 N on ONE rail tip
k_tip = 2*100.0/s1                                         # N/mm for both rails
m_tip = T10["platform_arm_kg"] + 4.0                       # platform at the stop (8 kg) + end strip/joist/blocks (about 4 kg, ASSUMED)
print(f"end bounce: tip stiffness {k_tip:.0f} N/mm (both rails), moving mass about {m_tip:.0f} kg -> {math.sqrt(k_tip*1000/m_tip)/(2*math.pi):.0f} Hz (rails only, the OSB strip adds stiffness)")
F_stop = 200.0                                             # N along x on a stop: the servo stall (30 kg.cm at the 19.1 mm pulley is about 150 N) plus a bump, ASSUMED
print(f"racking from a {F_stop:.0f} N push on a stop (along x): {F_stop/kx:.2f} mm of top travel (both stops are on the end joists, which sit between the rails)")
print(f"racking pass numbers: along {50/kx:.2f} mm and across {50/ky:.2f} mm at 50 N predicted (6 across braces); with only the 4 corner across braces it would be {50/(ky-2*3*EIw/(h*1000)**3):.2f} mm")

# ---- the rails are spliced (92-1/4 + 27-3/4 in, a 21 in sister board, 6 nails a side). Bounds: continuous (best), a rotational spring from nail slip (estimate), a free hinge (worst).
# Spring: each nail group (6 nails, 1 N/um = 1000 N/mm each, nails within about 76 mm of the group centre in x and 19 mm in height: r^2 about 6000 mm2) gives 6 x 1000 x 6000 = 3.6e7 N.mm/rad;
# two groups in series (rail to sister, sister to rail) = 1.8e7 N.mm/rad = 1.8e4 N.m/rad. ASSUMED nail stiffness, as in the racking model above.
KTH = 1.8e4
print("\n--- rail splice: continuous (best) / nailed sister board (spring, estimate) / free hinge (worst) ---")
def tip(kw_a, kw_b, x):                                    # two rails share a load at x on the centre line by equal deflection (end joist and OSB couple them)
    ka = 250.0/beam_sag(sup, P=(x, 250.0), **kw_a)[int(round(x/3.048*240))]; kb = 250.0/beam_sag(sup, P=(x, 250.0), **kw_b)[int(round(x/3.048*240))]; return 500.0/(ka + kb)
cases = (("continuous", {}), ("spring", {"hinge": 2.343, "k_theta": KTH}), ("hinge", {"hinge": 2.343}))
for lab, kw in cases:                                      # same station on both rails (as drawn)
    print(f"both rails spliced at 2343 mm, {lab:10s}: 500 N on the LEFT end {tip(kw, kw, 0.0):.2f} mm, RIGHT end {tip(kw, kw, 3.048):.2f} mm; 100 N on the splice line {tip(kw, kw, 2.343)*0+100/(2*100.0/ (beam_sag(sup, P=(2.343, 100.0), **kw)[int(round(2.343/3.048*240))]) ) + joist:.2f} mm")
kwB = lambda kw: ({"hinge": 0.705, **{k: v for k, v in kw.items() if k != "hinge"}} if kw else {})
for lab, kw in cases[1:]:                                  # staggered: rail B turned end for end (splice at 705 mm)
    print(f"STAGGERED (A at 2343, B at 705), {lab:10s}: 500 N on the LEFT end {tip(kwB(kw), kw, 0.0):.2f} mm, RIGHT end {tip(kwB(kw), kw, 3.048):.2f} mm")
