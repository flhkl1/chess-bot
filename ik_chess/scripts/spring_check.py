"""Check the sim's shoulder-spring tendon against the spec (src/robot/arms/README.md 'Shoulder spring', print kit stl/springs/world meshes).
Prints anchors relative to the lift axis, pin centres of the kit meshes vs the sites, length / force over the lift range."""
import mujoco, numpy as np
from ik_chess import scene, springviz
from ik_chess.geometry import layout_for

L = layout_for(0.057, "long", border=0.025, two_robots=False)
m, _ = scene.build(L, arm="long", with_pieces=False)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
pf = "r0_"
ja = m.joint(pf + "shoulder_lift").qposadr[0]
sh, ua = m.body(pf + "shoulder").id, m.body(pf + "upper_arm").id
ax = d.xanchor[m.joint(pf + "shoulder_lift").id].copy()
# arm-plane coordinates: r forward (away from the pan axis along the arm), z up, from the lift axis, at q = 0
pan = d.xanchor[m.joint(pf + "shoulder_pan").id].copy()
fwd = d.xaxis[m.joint(pf + "shoulder_lift").id]; up = np.array([0, 0, 1.0])
f = np.cross(fwd, up); f /= np.linalg.norm(f)
if f @ (ax - pan) < 0: f = -f
for nm in ("spring_base", "spring_arm"):
    p = d.site_xpos[m.site(pf + nm).id] - ax
    print(f"{nm}: r={f@p*1000:+.1f} mm  z={p[2]*1000:+.1f} mm  lateral={(p@fwd)*1000:+.1f} mm  (spec: base r=-110 z=+40; arm r=-25 z=+58 at q=0 with the link vertical)")
for nm in ("spring_base", "spring_arm"):
    print(nm, "site world (mm)", np.round(d.site_xpos[m.site(pf + nm).id] * 1000, 1), "(kit: base (-40.8, -18.3, 156.6), arm (44.2, -18.3, 174.6) in the arm-XML frame, + 5.5 mm table raise in z)")
mujoco.mj_forward(m, d)
print("\nlift_deg  length_mm  force_N (K=%.0f N/m, L0=%.0f mm)" % (m.tendon_stiffness[0], 1000 * m.tendon_lengthspring[0][1]))
rows = {}
for deg in (-60, -57, -45, -30, 0, 30, 60, 90):
    d.qpos[:] = 0; d.qpos[ja] = np.radians(deg); mujoco.mj_forward(m, d)
    Ln = d.ten_length[0]; F = m.tendon_stiffness[0] * max(Ln - m.tendon_lengthspring[0][1], 0)
    rows[deg] = (Ln * 1000, F); print(f"{deg:6d} {Ln*1000:9.1f} {F:8.1f}")
lifts = np.radians(np.linspace(-57, 99, 400)); Ls = []
for q in lifts:
    d.qpos[:] = 0; d.qpos[ja] = q; mujoco.mj_forward(m, d); Ls.append(d.ten_length[0])
print("working range -57..+57 deg: L %.1f..%.1f mm" % (1000 * min(Ls[:int(400 * 114 / 156)]), 1000 * max(Ls[:int(400 * 114 / 156)])))
