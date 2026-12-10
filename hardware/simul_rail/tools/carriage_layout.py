"""Carriage layout check for the 10 ft simul table (option D, plank layout rev 5: arm faces +x, drive in FRONT of the base). DRAFT, ESTIMATES, nothing built.

Prints every position used on sheets B1, B2, C and D, the travel limits, and the clearance table at BOTH travel limits.
Platform frame: x along the rail, origin at the plank centre (plank 525 x 152.4, x -227..298), y across, arm pan axis at x = +48 (a design choice, free in [-32, +49]).
Orientation (rev 4): the arm points along +x at shoulder_pan = 0 (so101_long.xml: shoulder body x +38.8 mm, flipped 180 deg about y, arm extends toward base +x).
Table frame: x_table = c + x, c = platform centre.  Pure stdlib.  python3 carriage_layout.py

Sources of the fixed numbers (all read from the repo, none measured):
  lugs from base_frame_spec.json (stl x,z): pair z = 76 is 30.8 mm AHEAD of the pan axis (z 45.2), y +-40; pair z = -26 is 71.2 mm BEHIND it, y +-35.
  (rev 3 had them mirrored: front pair at x = 17.2, i.e. the arm facing -x, toward the mast: corrected in rev 4)
  base 110.6 x 87 mm (base_plate.png), frame wall 5 mm + 0.3 clearance, lug boss R 9 (build_base_frame.py)
  truck 64 long, tower y +-17 about the tube axis (z 12 to 41 above the axis), inner face 7 mm from y = 0 (option_d_parts.py)
  spring-post keep-out r = 79.6 mm round the pan axis (base_plate.png: 'keep it clear')
"""
import math

PAN = 48.0                      # pan axis, platform frame
TOP_L = 3048.0                  # table top
STOP = 30.0                     # end stop length on the tube (D, S7 7.1)
TUBE_Y = 41.0
PLANK_X = (-227.0, 298.0)         # rev 5: 525 x 152.4 plank (6 in rip, geometry rev 8), NOT centred on the frame origin (frame origin = pan axis - 48, the reach scans' carriage reference)
LUGS = [(PAN + 30.8, 40.0), (PAN + 30.8, -40.0), (PAN - 71.2, 35.0), (PAN - 71.2, -35.0)]   # (78.8, +-40) front pair, (-23.2, +-35) rear pair
BOSS_R = 9.0
ANCHOR_X, ANCHOR_L = 15.0, 26.0                          # belt anchor bar: centre table x 15, 26 long (file belt_anchor_posts.x_centres / footprint)
BASE_X = (PAN - 61.2, PAN + 25.8)                         # stock base -13.2 .. 73.8 (rear 61.2 behind the axis, front 25.8 ahead: base_plate.png / draw_base_plate.py)
BASE_Y = 55.3
FRAME_X = (BASE_X[0] - 5.3, BASE_X[1] + 5.3)            # printed capture frame wall 5 + clearance 0.3
BOSS_X = (min(l[0] for l in LUGS) - BOSS_R, max(l[0] for l in LUGS) + BOSS_R)   # 8.2 .. 128.2
KEEPOUT_R = 79.6
TRUCK_L = 64.0
SLOT_L = 66.0
EDGE_MIN = 16.0                 # insert to slot edge (my rule)
GAP = 6.0                       # my margin between a tower and a boss, or an idler and a tower face
CRADLE = (60.0, 38.0)           # servo_cradle.stl x, y (placeholder pattern)
CRADLE_Y = (-24.0, 14.0)        # C: cradle y range, servo output axis at y = -5
PULLEY_Y = -5.1                 # pulley centre y (belt line y = 0 is tangent on the +y side of the idler pair)
PULLEY_R_FL = 21.0              # flange radius
PITCH_R = 19.1
IDLER_DX, IDLER_DY, IDLER_R = 32.0, 8.0, 8.0            # idlers at (px -+ 32, +8) radius 8 (A page 5.2: 32 either side)


def layout():
    """Rev 5: drive IN FRONT of the base (arm faces +x). Rear truck right behind the base, front truck beyond the idlers."""
    px = math.ceil(PAN + KEEPOUT_R + CRADLE[0] / 2)       # cradle near edge just outside the keep-out circle -> 158
    idlerA, idlerB = px - IDLER_DX, px + IDLER_DX
    rear_face = min(BOSS_X[0] - GAP - 2.0, min(l[0] for l in LUGS) - EDGE_MIN - (SLOT_L - TRUCK_L) / 2)   # tower face: 8 mm from the boss and slot edge 16 mm from the rear lug insert
    rear_c = rear_face - TRUCK_L / 2
    front_face = idlerB + IDLER_R + GAP
    front_c = front_face + TRUCK_L / 2
    return dict(px=px, idlerA=idlerA, idlerB=idlerB, rear_c=rear_c, front_c=front_c,
                ext_back=rear_c - TRUCK_L / 2, ext_front=front_c + TRUCK_L / 2)


def limits(L):
    c_min = STOP - L["ext_back"]
    c_max = TOP_L - STOP - L["ext_front"]
    return c_min, c_max


def main():
    L = layout()
    c_min, c_max = limits(L)
    print("base footprint x %.1f..%.1f, y +-%.1f; frame x %.1f..%.1f; lug bosses x %.1f..%.1f" % (*BASE_X, BASE_Y, *FRAME_X, *BOSS_X))
    for k in ("px", "idlerA", "idlerB", "rear_c", "front_c", "ext_back", "ext_front"):
        print("%-10s %8.1f" % (k, L[k]))
    print("platform-centre travel c = %.1f .. %.1f  (%.1f mm);  D rev 2: 137 .. 2911 (2774)" % (c_min, c_max, c_max - c_min))
    print("pan-axis travel p = c + 48 = %.1f .. %.1f ;  D rev 2: 185 .. 2959" % (c_min + PAN, c_max + PAN))
    mid = TOP_L / 2
    print("symmetric half-range about table centre: %.0f (D rev 2: 1339)" % min(mid - (c_min + PAN), c_max + PAN - mid))
    # clearances (all must be >= 0; margin chosen above)
    rows = []
    rows.append(("rear tower front face to boss edge (8 wanted)", BOSS_X[0] - (L["rear_c"] + TRUCK_L / 2)))
    rows.append(("idler B right edge to front tower rear face (6 wanted)", (L["front_c"] - TRUCK_L / 2) - (L["idlerB"] + IDLER_R)))
    rows.append(("rear lug insert to rear slot edge, minus 16 mm rule", (min(x[0] for x in LUGS)) - (L["rear_c"] + SLOT_L / 2) - EDGE_MIN))
    dist = (L["px"] - CRADLE[0] / 2) - PAN
    rows.append(("cradle near edge to pan axis minus keep-out r 79.6", dist - KEEPOUT_R))
    rows.append(("pulley flange (y %.1f + %.0f) to tube inner edge (29.3)" % (PULLEY_Y, PULLEY_R_FL), (TUBE_Y - 11.7) - (PULLEY_Y + PULLEY_R_FL) if PULLEY_Y > 0 else (TUBE_Y - 11.7) - (-PULLEY_Y + PULLEY_R_FL)))
    rows.append(("pulley flange (y min) to tube inner edge", (TUBE_Y - 11.7) - (abs(PULLEY_Y - PULLEY_R_FL))))
    rows.append(("rear anchor bar base (x 2..28, file footprint 26) to the nearest truck face (x 30 at the stop; +-1 mm end-stop position)", STOP - (ANCHOR_X + ANCHOR_L / 2)))
    for name, v in rows:
        if v is not None:
            print("  %-64s %7.1f mm %s" % (name, v, "OK" if v >= 0 else "** CONFLICT **"))
    print("slots (66 long, through the plank, x): rear %.1f..%.1f, front %.1f..%.1f" % (L["rear_c"] - 33, L["rear_c"] + 33, L["front_c"] - 33, L["front_c"] + 33))
    print("plank end margin: rear slot to rear end %.1f, front slot to front end %.1f" % ((L["rear_c"] - 33) - PLANK_X[0], PLANK_X[1] - (L["front_c"] + 33)))
    for name, c in (("REAR STOP", c_min), ("FRONT STOP", c_max)):
        print("--- at the %s: platform centre c = %.1f (table x)" % (name, c))
        print("   truck faces: rear %.1f, front %.1f (stops at %.0f and %.0f)" % (c + L["ext_back"], c + L["ext_front"], STOP, TOP_L - STOP))
        print("   pan axis %.1f; plank ends %.1f .. %.1f (table 0 .. %.0f); idler A left edge %.1f, idler B right edge %.1f" % (c + PAN, c + PLANK_X[0], c + PLANK_X[1], TOP_L, c + L["idlerA"] - IDLER_R, c + L["idlerB"] + IDLER_R))
        print("   mast post x = %.1f; cameras x = %.1f and %.1f" % (c - 190, c - 365, c - 215))
    # anchors: belt clamp on a bar across each end stop, at table x = 15 (rear) and 3033 (front)
    a_r, a_f = STOP / 2, TOP_L - STOP / 2
    for name, c, a, edge in (("rear", c_min, a_r, c_min + L["idlerA"] - IDLER_R), ("front", c_max, a_f, c_max + L["idlerB"] + IDLER_R)):
        print("belt strand, %s: anchor x = %.0f, pulley group edge %.1f at its stop: strand %.0f mm (needs > 40)" % (name, a, edge, abs(edge - a)))
    # rev 5f (audit 2 B2): the PLANK overhangs the anchor posts at both stops; post and cap top z 41 must clear the underside (62 - t) for the plywood I design to (17.5 .. 18.5 mm; 19.0 as a margin check)
    POST_X, POST_TOP = 28.0, 41.0
    for name, c, lo, hi in (("rear", c_min, 2.0, 28.0), ("front", c_max, TOP_L - 28.0, TOP_L - 2.0)):
        covered = c + PLANK_X[0] <= hi and c + PLANK_X[1] >= lo
        print("plank over the %s anchor post (x %.0f..%.0f): %s; clearance to the underside at t = 18.5 / 19.0 mm: %.1f / %.1f (needs > 0)" % (name, lo, hi, "COVERS it" if covered else "clear", 62 - 18.5 - POST_TOP, 62 - 19.0 - POST_TOP))
    print("belt length ~ %.0f mm clamp to clamp + 2 x 100 tail + S-bend extra ~ 80 (5 m belt is enough)" % (a_f - a_r))
    # roll stiffness, D's model: trucks 4 x 0.53 N/um x 0.041^2 in series with the plank torsion of two sections
    k_tr = 4 * 0.53e6 * 0.041 ** 2
    GJ = 172.0                                           # 0.307 x 152.4 x 18.3^3 mm4 x G 0.6 GPa (G assumed, as D)
    xs_r = min(l[0] for l in LUGS) - L["rear_c"]
    xs_f = L["front_c"] - max(l[0] for l in LUGS)
    k_pl = GJ / (xs_r / 1000.0) + GJ / (xs_f / 1000.0)
    k_tot = 1 / (1 / k_tr + 1 / k_pl)
    print("roll: trucks %.0f; plank torsion %.0f (%.0f mm rear + %.0f mm front sections) -> %.0f N.m/rad (D rev 2: 2580; sim clean to 1210)" % (k_tr, k_pl, xs_r, xs_f, k_tot))
    xd_r, xd_f = 40.0, 40.0
    kd = GJ / (xd_r / 1000) + GJ / (xd_f / 1000)
    print("   same model for D rev 2 (40 mm sections): trucks %.0f, plank %.0f -> %.0f" % (k_tr, kd, 1 / (1 / k_tr + 1 / kd)))
    # power
    print("power: typical %.1f A, worst %.1f A at 12 V" % (3.4 + 0.23 + 1.1, 2 * 2.7 + 1.7 + 1.1))
    for awg, mm2 in (("0.5 mm2 (C/D)", 0.5), ("1.5 mm2 (16 AWG)", 1.5), ("2.5 mm2 (14 AWG)", 2.5)):
        r = 2 * 4.0 * 17.2e-3 / mm2
        print("   %-18s 4 m pair %.3f ohm: drop %.2f V at 8.2 A, %.2f V at 4.7 A" % (awg, r, r * 8.2, r * 4.7))
    # mast
    E, I_tube = 200e9, (25.4 ** 4 - (25.4 - 2 * 1.214) ** 4) / 12 * 1e-12
    Lm = 0.635
    for name, k_foot in (("rigid foot (C's assumption)", None), ("foot + plank compliance, insert 0.6 N/um assumed, T foot", 1)):
        m_eff = 0.40 + 0.25 + 0.236 * 0.77            # 4 cameras + printed head + tube share (0.77 kg: 1.21 kg/m x 0.635)
        c_beam = Lm ** 3 / (3 * E * I_tube)
        c_foot = 0.0
        if k_foot:
            k_ins = 0.6e6
            Kx = 2 * k_ins * (0.082 / 2) ** 2 * 2         # tongue insert vs two rear inserts, 82 mm lever (rough)
            Ky = 4 * k_ins * 0.045 ** 2
            c_foot = Lm ** 2 / min(Kx, Ky)
        f = math.sqrt(1 / ((c_beam + c_foot) * m_eff)) / (2 * math.pi)
        print("mast f1 (%s): %.1f Hz" % (name, f))


if __name__ == "__main__":
    main()
