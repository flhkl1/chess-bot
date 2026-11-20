"""Is the long arm's shoulder spring in the TorqueModel (mj_inverse)? Static torque over a grid of shoulder/elbow poses with the tendon stiffness as built and zeroed."""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.world import SimWorld
w = SimWorld(layout_for(0.057, "long", two_robots=True, border=0.025), seed=3, arm="long")
w.reset_arms()
tm = Skills(w, 0).srv._torque_model()
st = tm.m.tendon_stiffness.copy()
print("ntendon", tm.m.ntendon, "stiffness", st)
z = np.zeros(5)
mx = 0.0
for lift in (-0.9, -0.6, -0.3, 0.0, 0.3, 0.6):
    for elb in (-0.5, 0.0, 0.5, 1.0, 1.5):
        q = np.array([0.0, lift, elb, 0.5, 0.0])
        tm.m.tendon_stiffness[:] = st
        a = tm.tau(q, z, z)
        tm.m.tendon_stiffness[:] = 0
        b = tm.tau(q, z, z)
        mx = max(mx, abs(a[1] - b[1]))
        print(f"lift {lift:5.1f} elbow {elb:4.1f}  shoulder tau with spring {a[1]:6.3f} without {b[1]:6.3f} N.m")
print("max |difference| on the shoulder:", round(mx, 3), "N.m  ->", "SPRING IS IN the torque model" if mx > 1e-3 else "SPRING IS NOT in the torque model (or slack everywhere on this grid)")
