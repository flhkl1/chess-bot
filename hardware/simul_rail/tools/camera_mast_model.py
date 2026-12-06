"""Camera mast for option C (2026-12-04): two stereo pairs on a mast on the carriage, one pair per board row (+y and -y). Frame: x along the beam, y across (0 = beam line), z up from the deck; ESTIMATES, pinhole model.
Board 57 mm squares: playing area 456 mm + 15 mm border each side = 486 mm; near edge 75 mm from the beam line (the plate's clearance), so the board spans y 75..561, x -243..+243 about the station.
python3 camera_mast_model.py"""
import math, itertools
import numpy as np
BOARD = dict(y0=75.0, y1=75.0+486.0, x0=-243.0, x1=243.0, zb=20.0, zp=20.0+37.0)   # board top 20 mm, tallest piece 37 mm
MARK_Y = 660.0                          # table markers up to 100 mm beyond the far edge
PAN_X = 48.0                            # pan axis is 48 mm ahead of the plate centre
def look(cam, tgt):
    f = np.array(tgt, float)-np.array(cam, float); f /= np.linalg.norm(f); up = np.array([0, 0, 1.0]); r = np.cross(f, up); r /= np.linalg.norm(r); u = np.cross(r, f); return f, r, u
def angles(cam, tgt, pts):
    f, r, u = look(cam, tgt); out = []
    for p in pts:
        v = np.array(p, float)-np.array(cam, float); z = v@f; out.append((math.degrees(math.atan2(v@r, z)), math.degrees(math.atan2(v@u, z)), np.linalg.norm(v), z))
    return out
def board_pts():
    b = BOARD; pts = []
    for x in (b['x0'], b['x1']):
        for y in (b['y0'], b['y1']): pts += [(x, y, b['zb']), (x, y, b['zp'])]
    pts += [(b['x0'], MARK_Y, 0.0), (b['x1'], MARK_Y, 0.0), (b['x0'], b['y0']-30, 0.0), (b['x1'], b['y0']-30, 0.0)]    # far marker strip and the strip between the plate and the board
    return pts
def seg_hits_box(p, q, lo, hi):
    p = np.array(p, float); q = np.array(q, float); d = q-p; t0, t1 = 0.0, 1.0
    for i in range(3):
        if abs(d[i]) < 1e-9:
            if p[i] < lo[i] or p[i] > hi[i]: return False
        else:
            a, b = (lo[i]-p[i])/d[i], (hi[i]-p[i])/d[i]; a, b = min(a, b), max(a, b); t0, t1 = max(t0, a), min(t1, b)
            if t0 > t1: return False
    return True
def occluded(cam, arm_top, plate_x=0.0):
    lo = (plate_x+PAN_X-60, -70, 62.0); hi = (plate_x+PAN_X+320, 70, arm_top)     # arm folded in its park pose (pan 0, along the beam): 380 long, 140 wide, up to arm_top
    pts = [(x, y, z) for x in (BOARD['x0'], 0, BOARD['x1']) for y in (BOARD['y0'], (BOARD['y0']+BOARD['y1'])/2, BOARD['y1']) for z in (BOARD['zb'], BOARD['zp'])]
    return sum(seg_hits_box(cam, p, lo, hi) for p in pts), len(pts)
def min_lens(cam, pts, margin=1.05):
    """smallest lens (field of view along the 1920 px axis) that holds every point, searching the aim point; both a landscape and a portrait mount; returns (L_deg, aim, orientation, depth at the far-rank centre)"""
    best = None
    for xt in range(-100, 176, 25):
        for yt in range(100, 526, 25):
            tgt = (PAN_X+xt, yt, 20.0); a = angles(cam, tgt, pts)
            if min(p[3] for p in a) <= 0: continue
            th = max(abs(math.radians(p[0])) for p in a)*margin; tv = max(abs(math.radians(p[1])) for p in a)*margin
            if th >= 1.45 or tv >= 1.45: continue
            land = max(2*th, 2*math.atan(math.tan(tv)*16/9)); port = max(2*tv, 2*math.atan(math.tan(th)*16/9))
            L, o = (land, "landscape") if land <= port else (port, "portrait")
            if best is None or L < best[0]: best = (L, tgt, o)
    return None if best is None else (math.degrees(best[0]), best[1], best[2])
if __name__ == "__main__":
    pts = board_pts(); far = (PAN_X, BOARD['y1'], BOARD['zp'])
    configs = {"A central mast, cameras on the beam line (y = +-25), baseline along x 150, mast at plate x = -190": [((-190-75, 25.0, z), (-190+75, 25.0, z)) for z in (600, 700, 800, 900)],
               "B corner posts on the plate (y = +-57.5, x = -137), vertical baseline 120": [((-137.0, 57.5, z), (-137.0, 57.5, z+120)) for z in (600, 700, 800)]}
    for name, lst in configs.items():
        print("==", name)
        for c0, c1 in lst:
            cc = tuple((np.array(c0)+np.array(c1))/2); r = min_lens(cc, pts)
            if r is None: print("  camera z", c0[2], ": no lens up to 160 deg holds the board"); continue
            L, tgt, o = r; f_px = 960/math.tan(math.radians(L/2)); zfar = angles(cc, tgt, [far])[0][3]; B = float(np.linalg.norm(np.array(c1)-np.array(c0)))
            occ = [occluded(c, top)[0] for top in (262.0, 350.0) for c in (c0,)]
            print(f"  cameras at z {c0[2]:.0f}/{c1[2]:.0f}: lens {L:.0f} deg on the 1920 px axis ({o}), aim at y {tgt[1]:.0f}; far rank {f_px/zfar:.2f} px/mm = {zfar/f_px:.2f} mm/px (a 57 mm square = {57*f_px/zfar:.0f} px); depth step at 0.3 px {zfar**2*0.3/(f_px*B):.1f} mm; rays blocked by the folded arm (top 262 / 350): {occ[0]} / {occ[1]} of 18")
    E, I = 210e9, (25**4-22**4)/12*1e-12
    for L, tip in ((0.64, 0.4), (0.84, 0.4)):
        m_tube = 1.1*L; k = 3*E*I/L**3; m_eff = tip+0.236*m_tube; f = math.sqrt(k/m_eff)/(2*math.pi)
        print(f"mast steel 25x25x1.5 tube, L {L} m, tip mass {tip} kg: first natural frequency {f:.0f} Hz; tip deflection per 1 m/s2 of carriage acceleration {tip/k*1e3:.3f} mm; 1/e decay at 0.5 percent damping {1/(0.005*2*math.pi*f):.2f} s; extra weight {(m_tube+tip+0.3)*9.81:.0f} N; acceleration moment {(m_tube*L/2+tip*L):.2f} N.m (swing 15)")


def placement_scan():
    """camera placement vs the near corner with the arm folded forward (box x -12..368, y +-70, z 62..top): cameras on short arms off the crossbar at y = yc, baseline along x (150) or vertical (120)"""
    print("== placement scan (18 rays per camera, as the reach agent's view check) ==")
    pts = board_pts(); far = (PAN_X, BOARD['y1'], BOARD['zp'])
    for kind in ("x", "z"):
        for zc in (700, 800, 900):
            for yc in (25.0, 60.0, 75.0, 100.0, 125.0):
                if kind == "x": c0, c1 = (-265.0, yc, zc), (-115.0, yc, zc); B = 150.0
                else: c0, c1 = (-190.0, yc, zc), (-190.0, yc, zc+120.0); B = 120.0
                cc = tuple((np.array(c0)+np.array(c1))/2); r = min_lens(cc, pts)
                if r is None: print(f"  base {kind} z {zc} y {yc:.0f}: no lens up to 160 deg"); continue
                L, tgt, o = r; f_px = 960/math.tan(math.radians(L/2)); zfar = angles(cc, tgt, [far])[0][3]
                bl = [occluded(c, top)[0] for top in (262.0, 350.0) for c in (c0, c1)]
                print(f"  baseline {kind} z {zc} y {yc:>5.0f}: lens {L:3.0f} deg, far rank {f_px/zfar:.2f} px/mm, depth step {zfar**2*0.3/(f_px*B):.1f} mm, blocked rays (top 262: cam1 {bl[0]} cam2 {bl[1]}; top 350: {bl[2]} {bl[3]}) of 18")
if __name__ == "__main__":
    placement_scan()
