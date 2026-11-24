"""p50/p99/max of joint lag and TCP deviation from an IK_TRACKLOG npy, split free space (planned clearance > 20 mm) vs near a piece."""
import sys, numpy as np
x = np.load(sys.argv[1]); err, dev, clr = x[:, 0], x[:, 1] * 1000, x[:, 2] * 1000
for name, m in (("all", np.ones(len(x), bool)), ("free (>20 mm)", clr > 20), ("near (<=20 mm)", clr <= 20), ("near (<=5 mm)", clr <= 5)):
    if m.sum() == 0:
        print(f"{name:16s} n=0"); continue
    print(f"{name:16s} n={m.sum():6d} lag rad p50 {np.percentile(err[m],50):.3f} p99 {np.percentile(err[m],99):.3f} max {err[m].max():.3f} | tcp dev mm p50 {np.percentile(dev[m],50):.2f} p99 {np.percentile(dev[m],99):.2f} max {dev[m].max():.2f}")
