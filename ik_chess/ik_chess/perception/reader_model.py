"""Structured model of the first 13-class reader's errors (percep-model, ordinary-light validation set: 2,635 boards, 168,640 squares; docs/percep_probe/val_error_structure_B_on.json).

Measured: per-square error 5.4e-3; 83% of errors are piece TYPE on occupied squares (Q/K, B/P, P/R; queens, black bishops and pawns dominate); empty squares 0.06% wrong; errors cluster within
boards (77.1% of boards exact vs 70.6% if independent). This module turns that into
  * ReaderChannel: class-dependent error rates e_c (per_true_class_err) and confusion destinations C[c, o] built from the measured top confusions (rest spread over the tall-piece and
    side-flip partners by the measured error kinds);
  * StructuredSensor: a per-BOARD hardness multiplier (Gamma, shape fitted to the 77.1% exact rate) and a SHARED error component: with probability s * e_c (scaled by the board hardness) a
    square gets an error that EVERY view repeats (same wrong class); the independent remainder is (1 - s) * e_c per view. `s` is the shared fraction and is a PARAMETER (sweep 0, 0.3, 0.6):
    the decisive value comes from paired real captures, nothing here claims it;
  * calibrated reported probabilities: P(true = t | read = r) from the measured confusions and class frequencies (what a calibrated reader would say), so the entropy sits among the
    tall-piece classes it really confuses.
Wrist views: error scale m_w relative to the measured single view (unknown; sweep) times the planner's geometry factor; `profile_gain` < 1 (HYPOTHESIS, default 1 = no benefit) multiplies
the tall-piece-pair errors of low-elevation profile views and `profile_decorr` (default 0) removes that share of the shared component from them."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

STRUCT = Path(__file__).resolve().parents[2] / "docs" / "percep_probe" / "val_error_structure_B_on.json"
CLS = "ePNBRQKpnbrqk"
TALL = [c for c, ch in enumerate(CLS) if ch.upper() in "PBRQK" and ch != "e"]       # classes whose confusions are shape confusions between tall pieces


def _load():
    return json.loads(STRUCT.read_text())


def _parse_pairs(d):
    return {k: float(v) for k, v in d.items()}


class ReaderChannel:
    def __init__(self, struct=None):
        d = struct or _load()
        pc = d["per_true_class_err_%"]
        key = lambda ch: "empty" if ch == "e" else ch
        self.n = np.array([pc[key(ch)][0] for ch in CLS], float)
        self.err = np.array([pc[key(ch)][1] for ch in CLS], float) / 100.0                     # P(wrong | true class)
        self.freq = self.n / self.n.sum()                                                   # class frequencies of the validation set (the reader's training-like prior)
        C = np.zeros((13, 13))
        idx = {ch: i for i, ch in enumerate(CLS)}
        tops = {}
        for k, v in d["top_confusions"].items():
            a, b = k.split(">")
            a = "e" if a == "empty" else a
            b = "e" if b == "empty" else b
            tops[(idx[a], idx[b])] = float(v)
        kinds = d["kinds_share_of_errors"]
        for c in range(13):
            row = np.zeros(13)
            for (a, b), v in tops.items():
                if a == c:
                    row[b] += v
            tot = row.sum()
            # the part of the row not covered by the listed confusions (the lists are the top ones only): spread over the same-colour tall partners, the side flip and empty, by the measured kinds
            rest = np.zeros(13)
            if c == 0:
                rest[[i for i in TALL]] = 1.0
            else:
                same = [i for i in TALL if i != c and (i >= 7) == (c >= 7) and i != 0]
                rest[same] += kinds["type_error"]
                flip = (c + 6) if c < 7 else (c - 6)
                rest[flip] += kinds["side_flip"]
                rest[0] += kinds["piece_to_empty"]
            rest[c] = 0
            rest /= rest.sum()
            w_listed = 0.0 if tot == 0 else min(0.85, tot / (tot + 25.0))                  # listed confusions dominate when they have counts
            row = (w_listed * row / tot if tot > 0 else 0) + (1 - w_listed) * rest
            row[c] = 0
            C[c] = row / row.sum()
        self.C = C
        # reported posterior of a calibrated reader: P(t | read r) ∝ freq[t] * P(read r | t)
        L = np.diag(1 - self.err) + self.err[:, None] * C                                  # L[t, r]
        post = self.freq[:, None] * L
        self.post = (post / post.sum(0, keepdims=True)).T                                  # post[r, t]
        self.mean_err = float((self.freq * self.err).sum())

    def likelihood(self, scale):
        """(64,13,13) channel L[s, c, o] for per-square error scales (64,): reads o of true class c."""
        e = np.minimum(self.err[None, :] * np.asarray(scale)[:, None], 0.9)                 # (64,13)
        L = e[:, :, None] * self.C[None]
        idx = np.arange(13)
        L[:, idx, idx] = 1 - e
        return L


def calibrate_clustering(ch: ReaderChannel, target_exact=0.771, n_boards=3000, seed=0):
    """Gamma shape k of the per-board hardness multiplier (mean 1) so that simulated boards (squares iid from the validation class mix, independent single-view reads)
    are exact 77.1% of the time, as measured, with the measured mean error. Smaller k = more clustering. -> k."""
    rng = np.random.default_rng(seed)
    cls = rng.choice(13, (n_boards, 64), p=ch.freq)
    best, bk = 9.0, None
    for k in (0.15, 0.2, 0.3, 0.4, 0.5, 0.7, 1.0, 1.5, 2.5, 5.0, 50.0):
        m = rng.gamma(k, 1.0 / k, n_boards)[:, None]
        wrong = rng.random((n_boards, 64)) < np.minimum(ch.err[cls] * m, 0.9)
        ex = float((~wrong.any(1)).mean())
        if abs(ex - target_exact) < best:
            best, bk = abs(ex - target_exact), k
    return bk


class StructuredSensor:
    """Per board: begin(truth, rng) draws the hardness and the shared errors; read(...) then produces one view's calibrated probabilities."""

    def __init__(self, shared=0.0, wrist_scale=1.0, profile_gain=1.0, profile_decorr=0.0, k=None, channel: ReaderChannel | None = None, fixed_scale=1.0):
        self.ch = channel or ReaderChannel()
        self.s, self.mw, self.pg, self.pd, self.mf = shared, wrist_scale, profile_gain, profile_decorr, fixed_scale
        self.k = calibrate_clustering(self.ch) if k is None else k

    def begin(self, truth, rng):
        self.truth, self.rng = np.asarray(truth), rng
        self.mult = float(rng.gamma(self.k, 1.0 / self.k))
        e = np.minimum(self.ch.err[self.truth] * self.mult, 0.9)
        ev = rng.random(64) < self.s * e                                                    # shared error events (the same wrong class in every view that sees the square)
        self.shared_cls = np.full(64, -1)
        for q in np.flatnonzero(ev):
            self.shared_cls[q] = rng.choice(13, p=self.ch.C[self.truth[q]])

    def read(self, vis_true, scale_rel=1.0, kind="fixed", elev=None):
        """One view -> probs (64,13). `scale_rel` multiplies the independent error (geometry quality); kind 'wrist' also gets m_w and the profile hypothesis.
        A square with a shared error event is read as that same wrong class by every view (except that profile views repeat it only with probability 1 - profile_decorr).
        Hidden squares read a confident random class."""
        ch, rng, truth = self.ch, self.rng, self.truth
        base = self.mf if kind == "fixed" else self.mw
        out = np.zeros((64, 13))
        self.last_reads = np.zeros(64, int)
        for q in range(64):
            c = int(truth[q])
            prof = kind == "wrist" and elev is not None and elev[q] <= 40.0
            gain = self.pg if (prof and c in TALL) else 1.0
            e = min(ch.err[c] * self.mult * base * scale_rel * gain, 0.9)
            if rng.random() >= vis_true[q]:
                r = int(rng.integers(13))                                                   # blind: confident garbage
            elif self.shared_cls[q] >= 0 and rng.random() >= (self.pd if prof else 0.0):
                r = int(self.shared_cls[q])
            elif rng.random() < (1 - self.s) * e:
                r = int(rng.choice(13, p=ch.C[c]))
            else:
                r = c
            out[q] = ch.post[r]
            self.last_reads[q] = r
        return out
