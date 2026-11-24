"""Board-level confidence with a LATENT per-board hardness (hierarchical Bayes), the principled replacement for 'product of per-square maxima'.

Why: boards are not independent bags of squares. percep-model measured 77.1% of boards exact against 70.6% if errors were independent: the same appearance (set, board, light) makes some
boards hard for every view. The product of per-square confidences ignores that; the sim grids show boards declared at 0.99 are only 80-96% exact even with no shared errors.

Model (same generative structure the simulation uses, and the structure the measured numbers describe):
  m ~ Gamma(k, 1/k)                   per-board hardness (mean 1, k = 0.5 fitted to the 77.1%)
  per square, true class c (prior pi = the reader's class frequencies, i.e. the prior its probabilities already contain),
  per view v seeing it with informativeness w_vs (the planner's visibility prediction; blind = uniform garbage):
      independent read   o ~ (1 - e) delta_c + e C[c, .]    with e = (1 - s) * min(m * scale_v * err_c, 0.9)
      shared event       with probability s * min(m * err_c, 0.9) every view reads the same wrong class w ~ C[c, .]
  Given m the squares are independent, so  board_conf = E_{m | reads}[ prod_s max_c post_s(c | reads, m) ]  with weights  w_m ∝ p(m) prod_s Z_s(m),
  Z_s(m) = sum_c pi_c p(reads_s | c, m). Disagreeing reads are improbable at small m, so disagreement within or across views moves weight to large m and LOWERS the board's confidence.
Inputs are the argmax read class per view, the informativeness weights and one error scale per view (1 = the measured single view; wrist views carry the planner's geometry scale and m_w).
Limits: this is calibrated only to the extent the channel (err_c, C, k, s) is: sim consistency is shown in sim_eval3; calibration on the real rig needs paired real captures, in bad light too."""
from __future__ import annotations

import numpy as np

from .reader_model import ReaderChannel


class HardnessPosterior:
    def __init__(self, channel: ReaderChannel | None = None, k=0.5, shared=0.0, n_grid=14, prior=None):
        self.ch = channel or ReaderChannel()
        self.k, self.s = k, shared
        self.pi = np.asarray(self.ch.freq if prior is None else prior, float)
        from scipy.stats import gamma
        qs = (np.arange(n_grid) + 0.5) / n_grid                     # equal prior mass grid of the Gamma(k, 1/k) hardness
        self.m = gamma.ppf(qs, k, scale=1.0 / k)
        self.logprior_m = np.full(n_grid, -np.log(n_grid))

    def _square_lik(self, reads, weights, scales, m):
        """p(reads_s | c, m) for all squares: (64,13)."""
        ch, s = self.ch, self.s
        V = len(reads)
        eind = np.minimum(m * np.asarray(scales)[:, None] * ch.err[None, :], 0.9) * (1 - s)             # (V,13)
        esh = np.minimum(m * ch.err * s, 0.9) if s > 0 else np.zeros(13)
        A = np.ones((64, 13))
        B = np.zeros((64, 13))
        idx = np.arange(64)
        prod_w = np.ones((64, 13))                                                                         # prod_v p(o_v | shared class w) over w (64, 13=w)
        for v in range(V):
            o = np.asarray(reads[v], int)
            w_v = np.asarray(weights[v], float)[:, None]
            L = np.zeros((13, 13))
            L[:] = eind[v][:, None] * ch.C
            L[np.arange(13), np.arange(13)] = 1 - eind[v]
            Lv = w_v * L[:, o].T + (1 - w_v) / 13.0                                                          # L[c, o_v] gathered per square -> (64,13)
            A *= Lv
            if s > 0:
                hit = (np.arange(13)[None, :] == o[:, None]).astype(float)                                 # [o_v == w] per candidate shared class w
                prod_w *= w_v * hit + (1 - w_v) / 13.0
        if s > 0:
            B = prod_w @ ch.C.T                                                                              # sum_w C[c, w] prod_v ..., (64, c)
            return (1 - esh)[None, :] * A + esh[None, :] * B
        return A

    def certify(self, reads, weights, scales):
        """-> dict(conf, marg (64,13) posterior marginal over classes, m_mean, conf_by_m)."""
        reads = [np.asarray(r, int) for r in reads]
        W = []
        PM = []
        for m in self.m:
            lik = self._square_lik(reads, weights, scales, m) * self.pi[None, :]
            Z = lik.sum(1)
            post = lik / np.maximum(Z[:, None], 1e-300)
            W.append(np.log(np.maximum(Z, 1e-300)).sum())
            PM.append(post)
        logw = np.array(W) + self.logprior_m
        w = np.exp(logw - logw.max())
        w /= w.sum()
        conf_m = np.array([np.prod(p.max(1)) for p in PM])
        marg = np.tensordot(w, np.stack(PM), axes=1)
        return dict(conf=float((w * conf_m).sum()), marg=marg, m_mean=float((w * self.m).sum()), conf_by_m=conf_m, weights=w)
