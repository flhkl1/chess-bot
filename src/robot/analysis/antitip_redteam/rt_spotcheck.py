"""Independent first-principles spot checks of the input wrenches (no anti-tip code).  Run: python rt_spotcheck.py"""
import numpy as np
from rt_model import NPZ
Z = np.load(NPZ, allow_pickle=True)
F, M, I, s, tcp = (Z["fol_stall06_" + k] for k in ("F", "M", "info", "s", "tcp"))
Mh = np.hypot(M[:, 0], M[:, 1]); i = int(Mh.argmax())
O = np.array([0.0388353, 0.0, 0.0624])
print("worst base moment sample: |M_h| %.1f N.m, F=%s, tcp=%s, q(deg)=%s, force dir=%s, s=%.1f N" % (Mh[i], F[i].round(1), tcp[i].round(3), np.degrees(I[i, :4]).round(0), I[i, 4:7].round(2), s[i]))
# first principles: arm vertical, TCP z above the pan point, horizontal offset r_h from the pan axis, lateral (out-of-plane) push resisted only by the pan servo
tau = 2.94
for r_h in (0.05, 0.074, 0.10):
    Fl = tau / r_h; H = tcp[i][2] - O[2]
    print(f"  r_h={r_h*1e3:.0f} mm: lateral stall force {Fl:.1f} N (capped 50), base moment F*H = {min(Fl, 50)*H:.1f} N.m")
print("  -> dataset 29.2 N.m is reproduced by tau_pan / r_h * H (pan lever only) = %.1f N.m" % (tau / np.hypot(*(tcp[i][:2] - O[:2])) * (tcp[i][2] - O[2])))
Hm = np.hypot(M[:, 0], M[:, 1])
print("percentiles of base horizontal moment over the 545k stall samples (N.m): 50%%=%.1f 90%%=%.1f 99%%=%.1f 99.9%%=%.1f max=%.1f" % tuple(np.percentile(Hm, [50, 90, 99, 99.9, 100])))
zt = tcp[:, 2]
print("TCP height of the samples with M_h > 20 N.m: min %.2f max %.2f m (only the near-vertical arm)" % (zt[Hm > 20].min(), zt[Hm > 20].max()))
print("moment at board-work heights (TCP z <= 0.25 m): max %.1f N.m" % Hm[zt <= 0.25].max())
