"""Orientation term for a walk-up board_conf (percep-model, PR #173).

Without calibration the board's four corners come back in cyclic order only, so a1 is one of 4 rotations. Each rotation gives a confident,
different read (the 1946 Haarlem board: board_conf 0.92-0.95 in all four). Two pieces of evidence, no game-state prior:
  parity  : a1 is a DARK square. Over squares the reader calls EMPTY, mean gray of light-parity ((f+r) odd) minus dark-parity ((f+r) even)
            squares is positive in the right orientation, negative in a 90 degree rotation, ~0 if too few empties. Rules out 2 of 4.
  layout  : (ON BY DEFAULT since 2026-11-24, user decision. It is a positional prior and picks the wrong rotation on a minority of endgames / advanced-pawn boards, so the reader ABSTAINS
            (oriented_conf stays below the gate, view_warnings.orientation_warnings says so) instead of guessing; measured: 0 wrong-rotation reads at oriented conf >= 0.9, see fit_orientation.py strata)
            white pieces are on the low ranks, black on the high ranks, kings likewise (an arbitrary or illegal position can break this; it is
            only evidence, weighted by a fitted logistic weight, never a rule). Separates the remaining 180 degree pair.
P(rotation k) = softmax_k(w . features_k). `oriented_conf` then gives the confidence that the read returned for a rotation is right:
the rotations whose reads are IDENTICAL (an empty board, a symmetric position) share the probability mass, so a board whose read does not
depend on orientation is not penalised.  All weights are fitted by fit_orientation.py on boards of known orientation; none are hand-set."""
import numpy as np

DARK = np.array([(k % 8 + k // 8) % 2 == 0 for k in range(64)])  # a1 (index 0) is dark
RANK = np.array([k // 8 for k in range(64)])


def parity_feature(gray64, pred64, min_each=4):
    """(mean gray of empty light-parity squares - mean gray of empty dark-parity squares) / 255; 0 if either set is smaller than min_each."""
    gray64, pred64 = np.asarray(gray64, float), np.asarray(pred64)
    empty = pred64 == 0
    d, l = empty & DARK, empty & ~DARK
    if d.sum() < min_each or l.sum() < min_each:
        return 0.0
    return float((gray64[l].mean() - gray64[d].mean()) / 255.0)


def layout_feature(pred64):
    """Rank evidence in [-1, 1]: (mean rank of black pieces - mean rank of white pieces)/7 averaged with the king term when both kings exist;
    0 when a side has no pieces (nothing to compare)."""
    pred64 = np.asarray(pred64)
    w, b = (pred64 >= 1) & (pred64 <= 6), pred64 >= 7
    if not w.any() or not b.any():
        return 0.0
    f = (RANK[b].mean() - RANK[w].mean()) / 7.0
    wk, bk = pred64 == 6, pred64 == 12
    if wk.any() and bk.any():
        f = 0.5 * (f + (RANK[bk].mean() - RANK[wk].mean()) / 7.0)
    return float(f)


def features(gray4, pred4):
    """gray4 (4,64), pred4 (4,64) argmax classes per rotation -> (4,2) [parity, layout]."""
    return np.array([[parity_feature(gray4[k], pred4[k]), layout_feature(pred4[k])] for k in range(4)])


def orientation_probs(F, w, use_layout=True):
    """F (4,2) [parity, layout]. use_layout=True (the DEFAULT since 2026-11-24, user decision): w = [parity weight, layout weight]; the rank layout breaks the 0/180 degree tie.
    It is a positional prior and can be wrong (endgames, advanced pawns), so the reader ABSTAINS: oriented_conf stays below the gate when the cues are not decisive.
    use_layout=False: geometry only, w is the parity weight (scalar or 1-vector); the 0/180 tie is reported as ~0.5/0.5."""
    F = np.asarray(F, float)
    if use_layout:
        z = F @ np.asarray(w, float)
    else:
        z = F[:, 0] * float(np.ravel(w)[0])
    z = z - z.max()
    p = np.exp(z)
    return p / p.sum()


def oriented_conf(board_conf4, pred4, p_rot):
    """board_conf4 (4,) read confidences, pred4 (4,64) reads, p_rot (4,) orientation probabilities.
    Returns (conf (4,), best): conf[k] = confidence that the read for rotation k is right = sum of p_rot*board_conf over all rotations whose read
    equals read k (so a read that does not depend on orientation keeps all the mass). best = argmax."""
    bc, p = np.asarray(board_conf4, float), np.asarray(p_rot, float)
    pred4 = np.asarray(pred4)
    out = np.zeros(4)
    for k in range(4):
        same = [j for j in range(4) if np.array_equal(pred4[j], pred4[k])]
        out[k] = sum(p[j] * bc[j] for j in same)
    return out, int(out.argmax())
