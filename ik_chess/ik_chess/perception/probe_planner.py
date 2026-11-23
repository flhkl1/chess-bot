"""Probe planner (#21): which wrist views, in which order, until the fused board read is trustworthy.

State is the fused per-square belief P (64,13) from percep-model's read_views (class order: empty, PNBRQK, pnbrqk; a1 = 0, index r*8+f).
No legality / game-state prior anywhere: squares are independent, so impossible boards (no kings, nine queens) are handled like any other.

Objective. board_conf = prod_s max_c P[s,c] (percep-model's first board_conf). A wrist look at pose j changes square s's expected error
by an amount that depends on how well pose j sees s (pixels per square, elevation, expected occlusion by neighbours under the CURRENT
beliefs). Observation model of a look (an ASSUMPTION until percep-model measures the wrist reader per range / elevation bin):
  with probability vis[j,s] the read is informative: it reports the true class with prob 1-eta[j,s], else a uniform other class;
  otherwise it carries no information. Fusion is tempered with exponent beta (< 1: looks at the same piece are correlated).
Gain of a pose = sum_s expected_after_accuracy(s) - current_accuracy(s) (first-order in -log board_conf). Greedy gain per second picks the
views (cost = joint-space travel time + dwell), then the picked views are ordered by exact TSP (<= 9 views, else 2-opt) from the current
pose. The caller observes, fuses with the real reads and calls plan() again: the plan is only ever used for its FIRST view if it likes."""
from __future__ import annotations

import itertools
from dataclasses import dataclass, field

import numpy as np

from .rig import Rig


@dataclass
class ObsModel:
    eta0: float = 0.01          # wrist read error at good quality (ASSUMPTION; sensitivity is reported, not tuned)
    px_ref: float = 80.0        # px per square at which eta0 holds
    px_min: float = 30.0        # below this the read is unusable
    el_min: float = 30.0        # viewing elevation (deg) below which errors double (low, grazing views)
    beta: float = 0.7           # tempering of the fusion of correlated looks

    table: tuple | None = None  # (px_edges, el_edges, eta[len(px_edges)+1, len(el_edges)+1]): MEASURED wrist error rates per pixel-size / elevation bin; overrides the formula

    @staticmethod
    def from_table(px_edges, el_edges, eta, **kw):
        """Drop in the measured wrist reliability: eta[i, k] = error rate for px in bin i of px_edges and elevation in bin k of el_edges (np.digitize bins)."""
        eta = np.asarray(eta, float)
        assert eta.shape == (len(px_edges) + 1, len(el_edges) + 1)
        return ObsModel(table=(tuple(px_edges), tuple(el_edges), eta), **kw)

    def eta(self, px, el):
        if self.table is not None:
            pe, ee, tab = self.table
            e = tab[np.digitize(px, pe), np.digitize(el, ee)]
            return np.where(px >= self.px_min, np.clip(e, 1e-6, 0.5), 1.0)
        e = self.eta0 * np.maximum(1.0, (self.px_ref / np.maximum(px, 1e-6)) ** 2) * np.where(el < self.el_min, 2.0, 1.0)
        return np.where(px >= self.px_min, np.minimum(e, 0.5), 1.0)


@dataclass
class Library:
    q: np.ndarray       # (n,5) joints, rad
    T: np.ndarray       # (n,4,4) T_robot<-cam, m
    px: np.ndarray      # (n,64)
    el: np.ndarray      # (n,64)
    rg: np.ndarray      # (n,64) mm
    vis: np.ndarray | None = None      # (n,64) expected visible fraction under the current occlusion beliefs

    @staticmethod
    def load(path):
        d = np.load(path)
        return Library(d["q"].astype(float), d["T"].astype(float), d["px"].astype(float), d["el"].astype(float), d["rg"].astype(float))

    def subset(self, idx):
        return Library(self.q[idx], self.T[idx], self.px[idx], self.el[idx], self.rg[idx], None if self.vis is None else self.vis[idx])

    def prune(self, per_square=12, min_px=40.0, max_size=2500, seed=0):
        """Keep, for every square, the `per_square` best poses by pixels (diverse: one per coarse pan/elevation cell first) plus a random fill."""
        rng = np.random.default_rng(seed)
        keep = set()
        for s in range(64):
            ok = np.flatnonzero(self.px[:, s] >= min_px)
            if len(ok) == 0:
                continue
            cell = (np.round(np.degrees(self.q[ok, 0]) / 15).astype(int) * 100 + np.round(self.el[ok, s] / 15).astype(int))
            order = ok[np.argsort(-self.px[ok, s] * (1 + 0.01 * rng.random(len(ok))))]
            seen, picked = set(), []
            for j in order:
                c = cell[np.flatnonzero(ok == j)[0]]
                if c not in seen:
                    seen.add(c)
                    picked.append(j)
                if len(picked) >= per_square:
                    break
            keep |= set(picked)
        keep = np.array(sorted(keep))
        if len(keep) > max_size:
            keep = rng.choice(keep, max_size, replace=False)
        return self.subset(keep)


def expected_accuracy_after(P, eta, vis, beta=0.7):
    """P (64,13), eta/vis (64,) of ONE view -> (64,) expected max-posterior after one tempered read. Informative with prob vis."""
    P = np.asarray(P, float)
    m1 = P.max(1)
    hit, miss = (1 - eta) ** beta, (eta / 12) ** beta                 # tempered likelihood of a reading given the true class
    cls = np.arange(13)[None, :]
    acc = np.zeros(len(P))
    for o in range(13):                                               # enumerate the 13 possible readings o
        lik = P * np.where(cls == o, hit[:, None], miss[:, None])     # unnormalised tempered posterior
        po = (P * np.where(cls == o, 1 - eta[:, None], eta[:, None] / 12)).sum(1)    # P(reading o) under the untempered channel
        acc += po * lik.max(1) / np.maximum(lik.sum(1), 1e-300)
    return vis * acc + (1 - vis) * m1


def expected_accuracy_after_ch(P, L, vis, beta=0.7):
    """Like expected_accuracy_after but with a class-dependent channel L (n,13,13)[s, true c, read o] (reader_model.ReaderChannel.likelihood): confusions concentrate in the tall-piece pairs,
    so the gain of a look is highest where the belief sits among classes the reader really mixes up."""
    P = np.asarray(P, float)
    m1 = P.max(1)
    acc = np.zeros(len(P))
    Lt = np.maximum(L, 1e-12) ** beta
    for o in range(13):
        lik = P * Lt[:, :, o]
        po = (P * L[:, :, o]).sum(1)
        acc += po * lik.max(1) / np.maximum(lik.sum(1), 1e-300)
    return vis * acc + (1 - vis) * m1


@dataclass
class Plan:
    views: list                    # library indices in visiting order
    times: list                    # seconds: leg k (from previous pose, first from the start pose) + dwell
    total_s: float
    predicted_board_conf: float
    gains: list = field(default_factory=list)
    covered: list = field(default_factory=list)   # per view: squares it contributes to (gain > 1e-6)
    reason: str = ""


def joint_time(q1, q2, vmax, accel_s=0.3):
    return float(np.max(np.abs(np.asarray(q1) - np.asarray(q2)) / vmax)) + accel_s


def path_time(path, vmax, accel_s=0.3):
    """Seconds to run a joint path (waypoints) at per-joint speed caps vmax."""
    pts = np.asarray(path, float)[:, :5]
    return float(np.sum(np.max(np.abs(np.diff(pts, axis=0)) / vmax, axis=1))) + accel_s


# Board-level cap (HARD limit until paired real captures bound it). Source: percep-model's measurement of the first 13-class reader, SINGLE view, ordinary light,
# 2,635 validation boards: 77.1% of boards exactly right (docs/percep_probe/val_error_structure_B_on.json: boards_exact = 0.7707779886148007). A board's confidence cannot honestly
# exceed what the reader is measured to deliver per board; fusing more views should raise the exact rate, but by how much (and in bad light) only paired real captures can show.
MEASURED_BOARD_ERROR_SINGLE_VIEW = 1.0 - 0.7707779886148007
# CAUTION (percep-model, PR #173): the number above is the IN-DISTRIBUTION board error of one set of conditions and is OPTIMISTIC for a walk-up board of an unseen set: there the single-view
# exact rate was 34.4% (Fenit) and 23.3% (ChessQ-30), board error 0.66-0.77, and the reader's own product board_conf cannot tell the two situations apart (held-out videos: conf 0.96 -> exact 0.885;
# unseen sets: 0.94 -> 0.72). Use it only as a labelled placeholder; prefer a per-source floor until paired real captures bound it. First DINOv2-B reader, not the final model.
BOARD_ERROR_BY_SOURCE = {"in_distribution_local_val": 1.0 - 0.7707779886148007, "unseen_fenit": 1.0 - 0.344, "unseen_chessq30": 1.0 - 0.233}


def certified_conf(P, shared_error_floor=0.0, board_error_floor=0.0):
    """Certified board confidence = min of three things: (a) the evidence product with each square capped at 1 - shared_error_floor (an UPPER bound, from real paired data, of P(all views of a
    square are wrong the same way)); (b) the same product's best case (1 - f)^64 is implied by (a); (c) 1 - board_error_floor, an upper bound of the board-level error that per-square
    probabilities do not carry (boards are not independent bags of squares: hard boards err more; single-view measured 22.9%, MEASURED_BOARD_ERROR_SINGLE_VIEW).
    The sim grids show that without (c) a board declared at 0.99 is only 80-96% exact (s = 0) and 63-82% (s = 0.3-0.6). The runner must set both floors from data, never leave them 0
    (ProbeSession defaults the board floor to the measured single-view number)."""
    c = float(np.prod(np.minimum(np.asarray(P).max(1), 1.0 - shared_error_floor)))
    return min(c, 1.0 - board_error_floor)


def board_conf(P):
    return float(np.prod(np.asarray(P).max(1)))


class ProbePlanner:
    def __init__(self, rig: Rig, lib: Library, obs: ObsModel | None = None, vmax_rad_s=None, dwell_s=0.7, target=0.99, shared_error_floor=0.0, prefer_profile=False, profile_bonus=2.0, channel=None, wrist_scale=1.0, empty_floor=None):
        self.rig, self.lib, self.obs, self.dwell, self.target = rig, lib, obs or ObsModel(), dwell_s, target
        self.leg, self._legs = None, {}
        self.floor, self.prefer_profile, self.profile_bonus = shared_error_floor, prefer_profile, profile_bonus
        self.channel, self.wrist_scale, self.empty_floor = channel, wrist_scale, empty_floor      # channel: reader_model.ReaderChannel (class-dependent confusions); empty_floor: ignore squares with P(empty) > 1 - empty_floor
        dps = np.asarray(rig.cfg.joint_speed_dps, float) if len(rig.cfg.joint_speed_dps) == 5 else np.zeros(5)
        v = np.where(dps > 0, np.radians(dps), rig.cfg.max_speed_rad_s)
        self.vmax = np.asarray(vmax_rad_s, float) if vmax_rad_s is not None else np.minimum(v, rig.cfg.max_speed_rad_s)

    # -- predictive occlusion of the candidate views under the CURRENT beliefs --------------------------------
    def update_visibility(self, P, n_boards=8, seed=0):
        from .visibility import expected_vis_from, sample_boards
        boards = sample_boards(self.rig, n_boards, P, np.random.default_rng(seed))
        lib = self.lib
        vis = np.zeros_like(lib.px)
        for j in range(len(lib.q)):
            sq = np.flatnonzero(lib.px[j] >= self.obs.px_min)
            if len(sq):
                vis[j, sq] = expected_vis_from(self.rig, lib.T[j, :3, 3] * 1000.0, sq, boards)[0]
        lib.vis = vis

    def _eta_vis(self):
        return self.obs.eta(self.lib.px, self.lib.el), (self.lib.vis if self.lib.vis is not None else (self.lib.px >= self.obs.px_min).astype(float))

    def _profile_weights(self, P):
        """(n,64) gain multipliers (HYPOTHESIS, off by default): for squares whose two likeliest classes are TALL pieces of different types (Q/K, B/P, P/R ...: shape confusions), low
        PROFILE views (<= 40 deg) get `profile_bonus` x the gain, high-oblique views (40-70 deg) half the extra, and near-top-down views (> 70 deg) half the gain: silhouettes
        separate these classes and are likely less correlated with the top-down fixed reads. Whether this lowers the shared-error rate f is for real paired data to show."""
        from .reader_model import TALL
        top2 = np.argsort(P, 1)[:, -2:]
        typ = lambda c: np.where(c == 0, -1, (c - 1) % 6)   # noqa: E731
        amb = np.isin(top2, TALL).all(1) & (typ(top2[:, 0]) != typ(top2[:, 1]))
        el = self.lib.el
        b = self.profile_bonus
        w = np.where(el <= 40, b, np.where(el <= 70, 1 + (b - 1) * 0.5, 0.5))
        return np.where(amb[None, :], w, 1.0)

    def _leg_time(self, qa, qb, key):
        """Seconds for the leg qa -> qb (None = no collision-free leg). Without a `leg` hook: straight joint interpolation (ONLY for the sim-logic evaluation;
        the runner must pass the twin's checked transit, see transit.TransitPlanner)."""
        if self.leg is None:
            return joint_time(qa, qb, self.vmax)
        if key not in self._legs:
            path = self.leg(np.asarray(qa, float), np.asarray(qb, float))
            self._legs[key] = None if path is None else path_time(path, self.vmax)
        return self._legs[key]

    def plan(self, P, q_now, max_views=12, leg=None, allow=None):
        """P (64,13) fused belief; q_now (5,) current joints. -> Plan (views in visiting order).
        leg(qa, qb) -> list of joint vectors | None: the planner's own collision-checked transit (None vetoes the leg). Selection is lazy-greedy: candidates are
        ranked by their OPTIMISTIC score (straight-line time, a lower bound on the real one) and legs are planned only down that list."""
        P = np.asarray(P, float).copy()
        self.leg, self._legs = (leg if leg is not None else self.leg), getattr(self, "_legs", {})
        self._legs = {k: v for k, v in self._legs.items() if k[0] != "start"}      # legs from the current pose are stale on every call
        eta, vis = self._eta_vis()
        if allow is not None:                       # (n,64) bool: (view, square) pairs that may count (e.g. looks from a NEW elevation / azimuth only)
            vis = vis * allow
        n = len(self.lib.q)
        chosen, gains, covered = [], [], []
        q0 = np.asarray(q_now, float)
        cur, cur_key = q0, "start"
        if (1.0 - self.floor) ** 64 < self.target:
            return Plan([], [], 0.0, certified_conf(P, self.floor), [], [], f"cannot certify: with shared_error_floor {self.floor:g} the best possible board_conf is {(1.0 - self.floor) ** 64:.3f} < {self.target}")
        pw = self._profile_weights(P) if self.prefer_profile else None
        while certified_conf(P, self.floor) < self.target and len(chosen) < max_views:
            cand = []
            for j in range(n):
                if j in chosen:
                    continue
                m = np.flatnonzero((vis[j] > 0.05) & (self.lib.px[j] >= self.obs.px_min))
                if len(m) == 0:
                    continue
                if self.empty_floor is not None:
                    m = m[P[m, 0] < 1.0 - self.empty_floor]
                    if len(m) == 0:
                        continue
                if self.channel is not None:
                    after = expected_accuracy_after_ch(P[m], self.channel.likelihood(self.wrist_scale * eta[j, m] / self.obs.eta0), vis[j, m], self.obs.beta)
                else:
                    after = expected_accuracy_after(P[m], eta[j, m], vis[j, m], self.obs.beta)
                gv = after - P[m].max(1)
                g = float((gv * pw[j, m]).sum()) if pw is not None else float(gv.sum())
                if g > 1e-7:
                    cand.append((g / (joint_time(cur, self.lib.q[j], self.vmax) + self.dwell), j, g, m, after))
            cand.sort(key=lambda c: -c[0])
            best, bj, bg = -1.0, None, None
            for opt, j, g, m, after in cand:
                if opt <= best:
                    break
                t = self._leg_time(cur, self.lib.q[j], (cur_key, j))
                if t is None:
                    continue
                if g / (t + self.dwell) > best:
                    best, bj, bg = g / (t + self.dwell), j, (g, m, after)
            if bj is None:
                break
            chosen.append(bj)
            gains.append(bg[0])
            covered.append(bg[1].tolist())
            P_new = P.copy()
            for s, acc in zip(bg[1], bg[2]):
                top = P[s].argmax()
                rest = P[s].copy()
                rest[top] = 0
                rest = rest / max(rest.sum(), 1e-12) * (1 - acc)
                P_new[s] = rest
                P_new[s, top] = acc
            P = P_new
            cur, cur_key = self.lib.q[bj], bj
        order = self._order(chosen, q0)
        times, prev, pk = [], q0, "start"
        for j in order:
            times.append(self._leg_time(prev, self.lib.q[j], (pk, j)) + self.dwell)
            prev, pk = self.lib.q[j], j
        reason = "target reached (predicted)" if board_conf(P) >= self.target else ("no feasible view adds information" if len(chosen) < max_views else "max_views")
        idx = [chosen.index(j) for j in order]
        return Plan(list(order), times, float(sum(times)), board_conf(P), [gains[i] for i in idx], [covered[i] for i in idx], reason)

    def _order(self, chosen, q0):
        """Visiting order of the chosen views by leg time (exact up to 8 views, 2-opt above). Infeasible legs cost inf; the selection order itself is a feasible tour."""
        if len(chosen) <= 1:
            return list(chosen)
        n = len(chosen)
        big = 1e9
        T = lambda a, b, key: (lambda t: big if t is None else t)(self._leg_time(a, b, key))   # noqa: E731
        D = np.array([[0.0 if i == k else T(self.lib.q[chosen[i]], self.lib.q[chosen[k]], (chosen[i], chosen[k])) for k in range(n)] for i in range(n)])
        d0 = np.array([T(q0, self.lib.q[c], ("start", c)) for c in chosen])
        cost = lambda p: d0[p[0]] + sum(D[p[i], p[i + 1]] for i in range(n - 1))   # noqa: E731
        if n <= 8:
            bp = min(itertools.permutations(range(n)), key=cost)
            return [chosen[i] for i in bp]
        p = list(range(n))                                  # the selection order is feasible: improve it by 2-opt
        improved = True
        while improved:
            improved = False
            for i in range(n - 1):
                for k in range(i + 1, n):
                    p2 = p[:i] + p[i:k + 1][::-1] + p[k + 1:]
                    if cost(p2) < cost(p) - 1e-9:
                        p, improved = p2, True
        return [chosen[i] for i in p]


def update_with_read(P, read_probs, w=None, beta=0.7, prior=None):
    """Fold one more view into the belief with percep-model's own fuse() (reader_bridge.fuse_update): tempered product, prior divided out once. Used by the sim harness; the runner uses
    reader.read_views. Falls back to the identical closed form only if the reader module cannot be loaded."""
    w = np.ones(64) if w is None else np.asarray(w, float)
    try:
        from .reader_bridge import fuse_update
        return fuse_update(P, read_probs, w, beta, prior)
    except Exception:                                   # noqa: BLE001  (module unavailable offline)
        pr = np.full(13, 1 / 13) if prior is None else np.asarray(prior, float)
        out = np.asarray(P, float) * (np.asarray(read_probs, float) / pr) ** (beta * w[:, None])
        return out / out.sum(1, keepdims=True)
