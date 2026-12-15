"""Option D (MPCNC pattern: 608 bearings in printed trucks on 3/4 in EMT conduit): stiffness, contact and layout numbers. ESTIMATES (Palmgren, Hertz, ring and beam bending), nothing tested.  python3 option_d_model.py"""
import math
E_ST = 210e9; NU = 0.3
def k_bearing_um(F):                       # 608 deep groove, no clearance (Palmgren, 7 balls of 3.97 mm), secant N/um
    q = 4.37*F/7; d = 0.436*q**(2/3)/3.97**(1/3); return F/d
def crossed_cyl(F, R1=11.0, R2=11.7):      # 608 race (R 11) on the tube (R 11.7), axes crossed: sphere-like Hertz contact with R = R1 R2 / (R1 + R2)
    Es = 1/(2*(1-NU**2)/E_ST); R = R1*R2/(R1+R2)*1e-3; a = (3*F*R/(4*Es))**(1/3); d = a*a/R; return d*1e6, 3*F/(2*math.pi*a*a)/1e6   # approach um (one contact), p_max MPa
def load_for_yield(sy=250.0):              # load at which p_max reaches 1.6 x yield (onset of plastic dent) on the tube
    lo, hi = 0.01, 500.0
    for _ in range(60):
        m = (lo+hi)/2; p = crossed_cyl(m)[1]
        if p < 1.6*sy: lo = m
        else: hi = m
    return lo
def tube(OD, t):
    I = math.pi/64*(OD**4-(OD-2*t)**4); return I                      # mm^4
def ring_k_um(t, OD, b=7.0):               # diametral compression of a thin ring under a line load b wide: d = 0.149 w R^3 / (E I'), I' = t^3/12 per mm  -> N/um
    R = (OD-t)/2; Ip = t**3/12; E = 2.0e5; d_per_N = 0.149*R**3/(E*Ip)/b; return 1/(d_per_N*1e3)
def span_k_um(OD, t, span=300.0, fixed=False):                          # tube between two clips, load at mid-span
    EI = 2.0e5*tube(OD, t); return (192 if fixed else 48)*EI/span**3/1e3
def truck_k_um(OD, t, F=40.0, span=300.0, printed=15.0):
    kb = k_bearing_um(F); dc = crossed_cyl(F)[0]; kc = F/dc; ko = ring_k_um(t, OD); ks = (span_k_um(OD, t, span)+span_k_um(OD, t, span, True))/2
    parts = dict(bearing=kb, contact=kc, ring=ko, tube_span=ks, printed=printed)
    return 1/sum(1/v for v in parts.values()), parts
def plank_K(t=18.3, w=150.0, L=75.0, G=0.6e9):
    """Roll stiffness of the plank alone, torsion of a thin plate (J = b t^3 / 3) over the length L from the arm base to each truck pair (both halves in parallel). G = 0.6 GPa is an ASSUMED in-plane shear modulus of plywood."""
    J = w*1e-3*(t*1e-3)**3/3; return 2*G*J/(L*1e-3)
def series(*K): return 1/sum(1/k for k in K)
if __name__ == "__main__":
    print("EMT 3/4 in: OD 23.4, wall 1.07 (nominal, check the tube): I =", round(tube(23.4, 1.07)), "mm4")
    print("crossed-cylinder contact 608 on EMT: ", {F: tuple(round(x, 1) for x in crossed_cyl(F)) for F in (10, 40, 100)}, "(approach um, p_max MPa); load at which p_max = 1.6 x 250 MPa:", round(load_for_yield(), 2), "N")
    kE = truck_k_um(23.4, 1.07)[0]; kI = truck_k_um(26.7, 2.3)[0]
    for name, k, parts in (("EMT 3/4 (wall 1.07)", kE, truck_k_um(23.4, 1.07)[1]), ("IMC/rigid 3/4 (OD 26.7, wall 2.3, ASSUMED)", kI, truck_k_um(26.7, 2.3)[1])):
        print(f"{name}: truck vertical stiffness {k:.2f} N/um  from " + ", ".join(f"{a} {b:.1f}" for a, b in parts.items()))
    L = 0.041
    for name, k in (("EMT", kE), ("IMC", kI)):
        Kt = 4*k*1e6*L*L
        for t, w in ((18.3, 150.0),):
            for Lp in (75.0, 40.0):
                Kp = plank_K(t, w, Lp); K = series(Kt, Kp)
                print(f"{name}: rails at +-41: trucks alone K = {Kt:,.0f} N.m/rad; plank {t} x {w:.0f} mm, base-to-truck {Lp:.0f} mm: K_plank = {Kp:,.0f}; TOTAL (series) {K:,.0f}; 3 N.m twist {3/K*1000:.2f} mrad = {3/K*500:.2f} mm at 0.5 m")
    print("old layout for comparison (rails at +-60, plank 260 x 19, trucks 150 from the base, EMT): trucks", f"{4*kE*1e6*0.06**2:,.0f}", "plank", f"{plank_K(19, 260, 150):,.0f}", "total", f"{series(4*kE*1e6*0.06**2, plank_K(19, 260, 150)):,.0f}")
    print("compressed side only (2 trucks per rail, one rail loaded): EMT", f"{2*kE*1e6*L*L:,.0f}")
    k = kE*1e6; print(f"one truck, two rows 36 mm apart: pitch stiffness about {k*0.018**2:,.0f} N.m/rad -> 10 N.m tilts it {10/(k*0.018**2)*1000:.0f} mrad (bench test number); two trucks 150 mm apart on a rail: pitch of the platform {4*kE*1e6*0.075**2:,.0f} N.m/rad (4 trucks x 0.075 m)")
    print("friction: 4 trucks x 6 bearings, preload 20 N each -> normal load", 24*20, "N x 0.004 =", round(24*20*0.004, 1), "N (+ weight)")
    print("heights: tube axis 30 mm above the table (tube bottom 18.3, top 41.7), truck bottom 28 below the axis (2 mm clear), flange 12 above the axis = 42; ply 18.3 + shim 1.7 -> platform top 62.0; plank underside 43.7 clears the tube top by 2.0")
