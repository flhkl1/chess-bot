"""Roll stiffness and unload model of the V-wheel carriage (option A), in the convention of docs/SIMUL_RAIL.md section 3f.

Stiffness. Doc convention (reproduced by doc_check()): only the wheels on the COMPRESSED side carry the roll moment, K = n * k * L^2.
This design (pinch wheels, vertical axes, one beam on each side of the carriage, every wheel pressed sideways by its eccentric into the V-groove of the beam's INNER face): all N wheels stay engaged
on both beams, K = N * k * Lc^2 (N = 18, Lc = 50 mm = y of the contact on the inner face); k = stiffness of one wheel's whole load path (contact + V-slot wall + M5 axle) in the roll direction.

Free body (REVIEW 2026-12-04; replaces the first draft's 9-wheel formula, which disagreed with its own far-wheel numbers). A wheel pressed horizontally with P into a 90 degree V-groove has flank
normals N1 = 0.707 (P + F) and N2 = 0.707 (P - F) for a vertical force F on that wheel: it holds F of either sign up to |F| = P (then one flank unloads). All N wheels share the roll couple:
F = M / (N Lc) on every wheel, plus the weight share W/N on the near-side wheels (the far side gets W/N the other way). The first flank to unload is the near-side wheel's:
    M_u = N Lc (P - W/N) = N Lc P - W Lc      (the far side unloads at N Lc P + W Lc).
'Unload' is where the wheel's stiffness collapses and the plate can start to lift. Preload has no stiffness term of its own here; derate() scales the contact stiffness with flank load^(1/3) (Hertz, an assumption).
M5 axle as a cantilever of length h: k_bolt = 3 E I / h^3 (the sideways stiffness of the axle).
Usage:  python3 wheel_roll_model.py"""
import math
TARGET = 7500.0; W_CARR = 37.0; SWING, STALL = 15.0, 29.0; REACH = 0.5
E_STEEL = 200e9

def K_doc(n_side, k_um, L): return n_side*k_um*1e6*L*L
def K_pinch(N, k_um, Lc): return N*k_um*1e6*Lc*Lc
def tip_mm(K, M): return M/K*REACH*1000
def k_min(N, Lc): return TARGET/(N*1e6*Lc*Lc)
def doc_check(): return [(k, round(K_doc(4, k, 0.055))) for k in (0.03, 0.1, 0.2, 1.0)]
def k_bolt_um(h_mm, d_mm=4.5):
    I = math.pi*(d_mm*1e-3)**4/64; return 3*E_STEEL*I/(h_mm*1e-3)**3/1e6          # N/um
def unload_moment(P, N=18, Lc=0.05, W=W_CARR): return N*Lc*P-W*Lc
def derate(M, P, N=18, Lc=0.05, W=W_CARR):
    """K at roll moment M relative to rest: both flanks of a wheel in parallel with Hertz k ~ load^(1/3); near wheels F = M/(N Lc) + W/N, far wheels F = M/(N Lc) - W/N"""
    out = []
    for sg in (+1, -1):
        F = M/(N*Lc)+sg*W/N; a, b = max(P+F, 0.0), max(P-F, 0.0); out.append((a**(1/3)+b**(1/3))/(2*P**(1/3)))
    return sum(out)/2
def rig_unload(P, N=4, Lc=0.05, W=4.9): return N*Lc*P-W*Lc                      # the rig: 2 wheels per beam, 0.5 kg plate
def tip_pass_mm(M, k_um, N=4, Lc=0.05): return M/(N*k_um*1e6*Lc*Lc)*REACH*1000
FRACS = (0.25, 0.44, 0.75)

# name, wheels per beam, beam half-spacing L (m)
LAYOUTS = [("A0  doc: 8 top wheels + 4 hold-down, L 55 (counted as 4 per side)", None, 0.055),
           ("A1  4 per beam, L 60", 4, 0.060), ("A2  6 per beam, L 60", 6, 0.060), ("A3  9 per beam, L 60  <- chosen", 9, 0.060),
           ("A4  9 per beam, L 65 (plate 150 wide)", 9, 0.065), ("A5  12 per beam, L 60 (does not fit the 300 mm plate with the base lugs)", 12, 0.060)]

def table(ks=(0.03, 0.1, 0.2, 0.5)):
    rows = []
    for name, n, L in LAYOUTS:
        if n is None: rows.append(dict(name=name, N=8, Lc=L, K=[round(K_doc(4, k, L)) for k in ks], kmin=round(TARGET/(4*1e6*L*L), 3))); continue
        Lc = L-0.010; N = 2*n
        rows.append(dict(name=name, N=N, Lc=Lc, K=[round(K_pinch(N, k, Lc)) for k in ks], kmin=round(k_min(N, Lc), 3)))
    return rows

if __name__ == "__main__":
    ks = (0.03, 0.1, 0.2, 0.5)
    print("doc check (4 wheels, L 55):", doc_check(), " doc: 363 / 1,210 / 2,420 / 12,100")
    print(f"{'layout':72s} N   K at k = {ks}   k needed for {TARGET:.0f}")
    for r in table(ks): print(f"{r['name']:72s} {r['N']:2d}  {r['K']}   {r['kmin']} N/um")
    for h in (26, 36, 46): print(f"M5 bolt cantilever {h} mm from the plate: sideways stiffness {k_bolt_um(h):.2f} N/um")
    Lc = 0.050
    for k in (0.03, 0.1, 0.17, 0.2, 0.3): print(f"chosen layout at k = {k}: K = {K_pinch(18, k, Lc):.0f} N.m/rad, tip shift for a 15 N.m swing {tip_mm(K_pinch(18, k, Lc), SWING):.1f} mm")
    print("doc convention, chosen layout (9 wheels, lever 50): k needed", round(TARGET/(9*1e6*Lc*Lc), 3), "N/um")
    print("--- unload moment and preload (free body, 18 wheels) ---")
    for P in (30, 35, 40, 60):
        mu = unload_moment(P); fl = SWING/(18*Lc)
        print(f"P {P} N: unload {mu:.1f} N.m (far side {mu+2*W_CARR*Lc:.1f}); swing at {SWING/mu*100:.0f}%, stall at {STALL/mu*100:.0f}%; far-wheel force change {fl:.1f} N at the swing; K retains {derate(SWING, P)*100:.0f}% at the swing, {derate(STALL, P)*100:.0f}% at the stall; rolling friction {18*P*0.01:.1f} N")
    print("preload for the swing at 50% of unload:", round((2*SWING+W_CARR*Lc)/(18*Lc), 1), "N; stall at 100%:", round((STALL+W_CARR*Lc)/(18*Lc), 1), "N; stall at 85%:", round((STALL/0.85+W_CARR*Lc)/(18*Lc), 1), "N")
    print("--- bench rig (2 wheels per beam, 0.5 kg plate) ---")
    for P in (30, 40, 60):
        mu = rig_unload(P); print(f"rig at {P} N: unload {mu:.2f} N.m")
        for fr in FRACS: M = fr*mu; print(f"   {fr*100:.0f}%: {M:.2f} N.m = {M/9.81/0.5:.2f} kg on 0.5 m; tip shift at k 0.22 / 0.17: {tip_pass_mm(M, 0.22):.2f} / {tip_pass_mm(M, 0.17):.2f} mm")
