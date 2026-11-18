"""Red-team: the DESK is the ground of the K5/K6 design.  Whole-system (desk + sheet + robots) tipping and sliding under the EXTERNAL loads only
(human hand on the follower / leader, leader yank).  Hand calc + MuJoCo free-body check.  python rt_desk.py [--sim]
Desk: top 0.74 m, legs on a 0.50 x 1.10 m rectangle (a 600 x 1200 classroom table), mass 10 / 15 / 20 kg; floor mu 0.15 / 0.3 / 0.5.
System on top: 700x800x18 ply sheet 6.05 kg, robot + base + board/clock 3.7 kg.  The clamps weld the sheet to the desk (internal)."""
import json, sys
from pathlib import Path
import numpy as np

OUT = Path(__file__).resolve().parents[4] / "results" / "antitip_redteam"
G = 9.81
H_TOP = 0.74 + 0.018            # sheet top above the floor
LEG = (0.50, 1.10)              # depth (along the arm = x), width (y)
M_SHEET, M_TOP = 6.05, 3.7
CASES = {  # name: (horizontal force N, TCP / hand height above the sheet top m)
    "follower human push 30 N at board height (z 0.15 m)": (30.0, 0.15),
    "follower human push 30 N, arm upright (z 0.78 m)": (30.0, 0.78),
    "follower pan stall against a fixed object, arm upright (40 N, z 0.78)": (39.7, 0.78),
    "leader hand pull 30 N (handle z 0.30 m)": (30.0, 0.30),
    "leader sustained 60 N pull (two-hand, z 0.30 m)": (60.0, 0.30),
    "leader yank 90 N sustained (z 0.30 m)": (90.0, 0.30),
}


def hand():
    rows = {}
    for md in (10.0, 15.0, 20.0):
        W = (md + M_SHEET + M_TOP) * G
        for name, (F, z) in CASES.items():
            H = H_TOP + z
            for tipaxis, half in (("pull along x (tips about the leg line, half depth)", LEG[0] / 2), ("pull along y (half width)", LEG[1] / 2)):
                tipSF = W * half / (F * H)
                rows[(md, name, tipaxis)] = tipSF
            for mu in (0.15, 0.3, 0.5):
                rows[(md, name, f"slide mu{mu}")] = mu * W / F
    return rows


def sim(md, mu, F_dir, F_N, z_hand, ramp=True, yank_ms=None, T=6.0):
    import mujoco
    # desk body: legs = 4 spheres; COM lumped: desk 0.4 m up, sheet at 0.749, robot+board 0.80 m, robot 0.35 m behind centre, 0.10 m off
    mT = md + M_SHEET + M_TOP
    com = (md * np.array([0, 0, 0.40]) + M_SHEET * np.array([0, 0, 0.749]) + M_TOP * np.array([-0.15, -0.10, 0.80])) / mT
    xml = f"""<mujoco><option timestep="0.0005" gravity="0 0 -9.81" integrator="implicitfast"/>
    <worldbody><geom name="floor" type="plane" size="5 5 .1" friction="{mu} 0.005 0.0001" condim="3" priority="1"/>
    <body name="desk" pos="0 0 0"><freejoint name="fj"/>
      <inertial pos="{com[0]} {com[1]} {com[2]}" mass="{mT}" diaginertia="{mT*(LEG[1]**2+0.75**2)/12} {mT*(LEG[0]**2+0.75**2)/12} {mT*(LEG[0]**2+LEG[1]**2)/12}"/>
      {''.join(f'<geom name="leg{i}" type="sphere" size="0.01" pos="{sx*LEG[0]/2} {sy*LEG[1]/2} 0.01" friction="{mu} 0.005 0.0001" condim="3" priority="1" solref="0.005 1"/>' for i,(sx,sy) in enumerate(((1,1),(1,-1),(-1,1),(-1,-1))))}
    </body></worldbody></mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    b = m.body("desk").id; p0 = np.array([-0.20, -0.10, H_TOP + z_hand])      # hand point (robot is 0.35 m behind centre, TCP 0.15 ahead of it)
    n = int(T / m.opt.timestep); lift_max = 0.0; sl = None; tilt_max = 0.0; lo = None
    u = np.asarray(F_dir, float); u /= np.linalg.norm(u)
    for i in range(n):
        t = i * m.opt.timestep
        if yank_ms is None:
            f = F_N * min(1.0, t / (T * 0.8))
        else:
            f = F_N if 1.0 <= t < 1.0 + yank_ms * 1e-3 else 0.0
        d.xfrc_applied[:] = 0
        R = d.xmat[b].reshape(3, 3); r = d.xpos[b] + R @ p0 - d.xipos[b]
        Fv = f * u; d.xfrc_applied[b, :3] = Fv; d.xfrc_applied[b, 3:] = np.cross(r, Fv)
        mujoco.mj_step(m, d)
        z = d.geom_xpos[[m.geom(f"leg{k}").id for k in range(4)], 2] - 0.01
        lift_max = max(lift_max, float(z.max()))
        if lo is None and z.max() > 0.002 and yank_ms is None: lo = f
        tilt_max = max(tilt_max, float(np.degrees(np.arccos(np.clip(d.xmat[b][8], -1, 1)))))
        if sl is None and np.hypot(*(d.qpos[:2])) > 0.01 and yank_ms is None: sl = f
    return dict(max_leg_lift_mm=lift_max * 1e3, slide_onset_N=sl, lift_onset_N=lo, max_tilt_deg=tilt_max, final_disp_mm=float(np.hypot(*d.qpos[:2]) * 1e3), flipped=bool(abs(d.xmat[b][8]) < 0.5))


if __name__ == "__main__":
    rows = hand()
    print("== hand calc: SF against tipping / sliding of the whole desk under EXTERNAL hand loads (SF < 1: it moves)")
    out = {}
    for (md, name, mode), v in rows.items():
        out[f"{md}kg|{name}|{mode}"] = v
    for md in (10.0, 15.0, 20.0):
        print(f" desk {md:.0f} kg (system {md+M_SHEET+M_TOP:.1f} kg)")
        for name in CASES:
            tx = rows[(md, name, 'pull along x (tips about the leg line, half depth)')]
            ty = rows[(md, name, 'pull along y (half width)')]
            print(f"   {name:72s} tip(x) {tx:5.2f} tip(y) {ty:5.2f} | slide mu .15 {rows[(md,name,'slide mu0.15')]:5.2f} .3 {rows[(md,name,'slide mu0.3')]:5.2f} .5 {rows[(md,name,'slide mu0.5')]:5.2f}")
    json.dump(out, open(OUT / "rt_desk_hand.json", "w"), indent=1)
    if "--sim" in sys.argv:
        res = {}
        for md in (10.0, 15.0, 20.0):
            for mu in (0.15, 0.3, 0.5):
                for dirn, dn in (((-1, 0, 0), "pull toward -x (operator side)"), ((0, 1, 0), "pull +y")):
                    r1 = sim(md, mu, dirn, 120.0, 0.30)                      # ramp 0 -> 120 N at 30 cm above the sheet (leader handle)
                    r2 = sim(md, mu, dirn, 90.0, 0.30, yank_ms=30.0, T=3.0)  # 90 N 30 ms yank
                    res[f"{md}|{mu}|{dn}"] = dict(ramp=r1, yank=r2)
                    print(f"desk {md:.0f} kg mu {mu} {dn:32s} ramp: slide onset {r1['slide_onset_N'] and round(r1['slide_onset_N'])} N, TIP onset (leg lift > 2 mm) {r1['lift_onset_N'] and round(r1['lift_onset_N'])} N, max tilt {r1['max_tilt_deg']:.0f} deg | yank 90N/30ms: disp {r2['final_disp_mm']:.1f} mm lift {r2['max_leg_lift_mm']:.1f} mm", flush=True)
        json.dump(res, open(OUT / "rt_desk_sim.json", "w"), indent=1, default=float)
