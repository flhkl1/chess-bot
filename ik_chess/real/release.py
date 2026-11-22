"""Release windows of a plan: from the tick the jaw starts opening after a grasp until the TCP is a piece height above the release height."""
import numpy as np


def release_windows(tw, plan, piece_h=0.04):
    """[(start, end)] tick windows from each release (the jaw command starts opening after a grasp checkpoint) until the TCP is a piece height above the release height."""
    g = np.asarray(plan.traj)[:, 5]
    z = np.array([tw.kin.fk(q[:5])[0][2] for q in plan.traj[::1]])
    wins = []
    cks = sorted(c[0] for c in plan.checkpoints)
    for ci, c in enumerate(cks):
        nxt = cks[ci + 1] if ci + 1 < len(cks) else len(g)
        i0 = next((i for i in range(c + 1, nxt) if g[i] > g[i - 1] + 1e-4 and g[i] > g[c] + 0.02), None)
        if i0 is None:
            continue
        i1 = next((i for i in range(i0, nxt) if z[i] >= z[i0] + piece_h), nxt - 1)
        wins.append((i0, i1))
    return wins
