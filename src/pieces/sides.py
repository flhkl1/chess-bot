# ruff: noqa: E741, SIM115, B007, B905, F841
"""Side (colour) assignment for arbitrary piece colours.

The square net outputs, per occupied square, a unit-norm embedding trained so that squares holding pieces of the
same side are close and different sides are far (pairwise loss), plus a predicted piece luminance. At board level:
  1. 2-means clustering of the embeddings of the occupied squares -> two clusters (A, B). No colour is hard-coded.
  2. Deciding which cluster is White:
     - 'lum'   : the cluster with the higher mean predicted luminance (deployable single-image rule, valid for
                 conventional light-vs-dark sets such as ChessReD),
     - 'start' : the cluster whose pieces sit nearer rank 1 (needs the board orientation, e.g. the known starting
                 position / fixed camera). This is what the real robot uses,
     - 'oracle': best of the 2 assignments per board (upper bound; used to separate clustering errors from the
                 assignment rule).
"""

import numpy as np


def two_means(e, iters=20):
    """e: (n,d) unit vectors. Returns labels (n,) in {0,1} (all 0 if n<2 or one tight cluster)."""
    n = len(e)
    if n < 2:
        return np.zeros(n, int)
    d = 1 - e @ e.T
    i, j = np.unravel_index(np.argmax(d), d.shape)
    c = np.stack([e[i], e[j]])
    lab = np.zeros(n, int)
    for _ in range(iters):
        lab = np.argmax(e @ c.T, 1)
        for k in (0, 1):
            if (lab == k).any():
                v = e[lab == k].mean(0)
                c[k] = v / (np.linalg.norm(v) + 1e-9)
    if d.max() < 0.25:  # one tight cluster: a board with only one side left; call all one side
        return np.zeros(n, int)
    return lab


def assign_sides(emb, occupied, lum=None, rank=None, rule="lum"):
    """emb (64,d), occupied (64,) bool, lum (64,) predicted luminance, rank (64,) the rank (0..7) of each square in
    chess coordinates. Returns side (64,) in {-1 empty, 0 White, 1 Black}, plus the cluster labels (64,)."""
    idx = np.nonzero(occupied)[0]
    lab = two_means(emb[idx])
    cl = -np.ones(64, int)
    cl[idx] = lab
    if len(idx) == 0:
        return cl, cl
    if rule == "oracle":
        return cl, cl  # caller picks the better of cl / 1-cl
    if rule == "lum":
        m = [lum[idx][lab == k].mean() if (lab == k).any() else -1 for k in (0, 1)]
        white = int(np.argmax(m))
    elif rule == "start":
        m = [rank[idx][lab == k].mean() if (lab == k).any() else 9 for k in (0, 1)]
        white = int(np.argmin(m))
    else:
        raise ValueError(rule)
    side = -np.ones(64, int)
    side[idx] = np.where(lab == white, 0, 1)
    return side, cl
