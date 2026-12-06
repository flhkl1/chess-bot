"""Option C sizing (2026-12-04): 608 skate bearings rolling on hardware-store steel angle, one GUIDE rail + one SUPPORT rail, spring-preloaded hold-down rollers under the rail's lip.
All numbers are ESTIMATES (Palmgren ball-bearing deflection, Hertz, beam bending); nothing is tested.  python3 roller_roll_model.py"""
import math
E_ST = 210e9; E_AL = 69e9; NU = 0.3
TARGET = 7500.0; LC = 0.060            # N.m/rad target; lever: rails at y = +-60 mm (same 140 mm plate as option A, boards stay at 75 mm)
Z_B, DW = 7, 3.97                       # 608: 7 balls of 5/32 in (3.97 mm)

def k_bearing_um(F):                    # secant radial stiffness N/um of a 608 with zero clearance at radial load F (Palmgren: d[um] = 0.436 Qmax^(2/3) / Dw^(1/3), Qmax = 4.37 F / Z)
    q = 4.37*F/Z_B; d = 0.436*q**(2/3)/DW**(1/3); return F/d
def k_line_um(F, l=5.0, R=11.0, E1=E_ST, E2=E_ST):   # Hertz line contact, 608 outer race (R 11 mm, about 5 mm effective width) on a flat: approach ~ (2F(1-nu^2)/(pi E l)) (1 + ln(...)), take 3.3x the first term
    Es = 1/((1-NU**2)/E1+(1-NU**2)/E2); d = 3.3*2*(F/l*1e3)*(1-NU**2)/(math.pi*E1)*1e0; return F/(d*1e6) if d else 1e9
def p_max_mpa(F, l=5.0, R=11.0, E1=E_ST, E2=E_ST):
    Es = 1/((1-NU**2)/E1+(1-NU**2)/E2); b = math.sqrt(4*F*(R*1e-3)/(math.pi*(l*1e-3)*Es)); return 2*F/(math.pi*b*l*1e-3)/1e6
def k_flange_um(t_mm, a_mm, w=7.0):     # flange of the angle as a cantilever from the corner, roller at distance a, width w
    I = (w*1e-3)*(t_mm*1e-3)**3/12; return 3*E_ST*I/(a_mm*1e-3)**3/1e6
def k_axle_um(L_mm=24.0, d_mm=8.0):     # M8 axle supported at both ends (fork), load at the middle
    I = math.pi*(d_mm*1e-3)**4/64; return 48*E_ST*I/(L_mm*1e-3)**3/1e6
def series(*ks): return 1/sum(1/k for k in ks)

def roller_k(F, t_mm, a_mm=14.0, bracket=40.0): return series(k_bearing_um(F), k_line_um(F), k_axle_um(), bracket, k_flange_um(t_mm, a_mm))

if __name__ == "__main__":
    F = 110.0
    print(f"608 at {F:.0f} N: bearing {k_bearing_um(F):.0f} N/um, race on rail {k_line_um(F):.0f}, axle (fork) {k_axle_um():.0f}, bracket 40 (assumed)")
    for t in (3.2, 4.8, 6.35):
        k = roller_k(F, t); print(f"flange {t} mm (roller 14 mm from the corner): flange {k_flange_um(t, 14):.1f} N/um -> per roller {k:.1f} N/um;  K = n x k x L^2: " + ", ".join(f"{2*n}x: {2*n*k*1e6*LC**2:,.0f}" for n in (1, 2, 3)) + f" N.m/rad  (target {TARGET:.0f})")
    k48 = roller_k(F, 4.8)
    for n in (2, 3): print(f"3/16 in angle, {n} top rollers per rail: compressed side only K = {n*k48*1e6*LC**2:,.0f} ({n*k48*1e6*LC**2/TARGET:.1f}x target); polymer V-wheel at k 0.2 to 0.6 with 9 per beam all engaged (option A): {18*0.2e6*0.05**2:,.0f} to {18*0.6e6*0.05**2:,.0f}")
    print("play: clearance c on one side tips the carriage c / (2 Lc) x 0.5 m:", [f"{c} mm -> {c/(2*LC)*0.5:.2f} mm" for c in (0.02, 0.05, 0.1)])
    print("--- contact stress (static, parked) ---")
    for F in (60, 110, 160): print(f"F {F} N: steel on steel p_max {p_max_mpa(F):.0f} MPa; steel roller on aluminium {p_max_mpa(F, E2=E_AL):.0f} MPa (A36 yield 250, 6061-T6 240; onset of yield about 1.6 x yield)")
    print("--- hold-down: roll couple on the tension rail ---")
    W = 37.0
    for M in (15.0, 29.0): print(f"M {M:.0f} N.m: tension rail needs {M/(2*LC)-W/2:.0f} N; with 2 hold-down rollers per rail each needs {(M/(2*LC)-W/2)/2:.0f} N of rigid preload (spring 20 N/mm compressed 7.5 mm = 150 N: +-0.5 mm of rail height changes it by +-10 N)")
    print("rolling friction: normal load ~ weight 37 + 8 x 100 N preload = 840 N x 0.004 = ", round(837*0.004, 1), "N (option A about 7 N)")
    print("--- drive: belt stretch at the carriage (EA 25 kN ASSUMED, L = 2.6 m) ---")
    EA, L = 25e3, 2.6
    for x in (0.3, 1.3, 2.3): k = EA/x+EA/(L-x); print(f"carriage at {x} m: {k/1e3:.0f} N/mm; 10 N arm reaction -> {10/(k/1e3):.2f} mm; servo holding torque {10*0.0191:.2f} N.m = {10*0.0191/2.94*100:.0f}% of stall")
