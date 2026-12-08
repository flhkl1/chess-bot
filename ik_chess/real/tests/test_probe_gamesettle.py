import numpy as np
from ik_chess import motion as MO
_LOG = []
_orig = MO.Skills._settle
def _spy(self, why):
    t = _orig(self, why)
    _LOG.append((why, round(float(t), 3)))
    return t
MO.Skills._settle = _spy
from real.tests.test_play_sim import game_run  # noqa: F401  (module fixture)

def test_probe(game_run):
    s, g, plans = game_run
    print('GAMEINFO plans', [(n, bool(getattr(p, 'ok', False)), str(getattr(p, 'why', ''))[:60]) for n, p in plans], 'twin.mo type', type(s.twin.mo).__mro__[:3], 'settle fn', MO.Skills._settle, 'PRECLOSE', MO.PRECLOSE_SETTLE, 'n settles', len(_LOG), 'mo.settle_log', len(getattr(s.twin.mo, 'settle_log', [])))
    log = list(_LOG)
    secs = [x for _, x in log]
    if not log:
        return
    pre = [x for w, x in log if w.startswith("before the slide")]
    post = [x for w, x in log if w.startswith("after")]
    import os
    # per pick = sum of its settles; picks are pairs where a slide happened, so also report plain per-settle stats
    print(f"GAMESETTLE tol={os.environ.get('IK_PRECLOSE_SETTLE_TOL','default')}: {len(log)} settles over {len(plans)} robot moves; per-settle median {np.median(secs):.3f} s max {max(secs):.3f} s; total {sum(secs):.2f} s; before-close median {np.median(pre):.3f} max {max(pre):.3f}; after-slide median {np.median(post) if post else 0:.3f} max {max(post) if post else 0:.3f}; capped {sum(1 for x in secs if x >= 0.99)}; ok {[bool(getattr(p, 'ok', False)) for _, p in plans]}")
