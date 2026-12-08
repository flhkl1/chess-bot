import numpy as np
from real.tests.test_play_sim import game_run  # noqa: F401  (module fixture)

def test_probe(game_run):
    s, g, plans = game_run
    log = list(getattr(s.twin.mo, "settle_log", []))
    secs = [x for _, x in log]
    pre = [x for w, x in log if w.startswith("before the slide")]
    post = [x for w, x in log if w.startswith("after")]
    import os
    # per pick = sum of its settles; picks are pairs where a slide happened, so also report plain per-settle stats
    print(f"GAMESETTLE tol={os.environ.get('IK_PRECLOSE_SETTLE_TOL','default')}: {len(log)} settles over {len(plans)} robot moves; per-settle median {np.median(secs):.3f} s max {max(secs):.3f} s; total {sum(secs):.2f} s; before-close median {np.median(pre):.3f} max {max(pre):.3f}; after-slide median {np.median(post) if post else 0:.3f} max {max(post) if post else 0:.3f}; capped {sum(1 for x in secs if x >= 0.99)}; ok {[bool(getattr(p, 'ok', False)) for _, p in plans]}")
