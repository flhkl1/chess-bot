"""SimWorld: the scene + servo + piece registry + ground-truth bookkeeping (used ONLY for scoring and for the
clearly-flagged oracle perception mode; the planner reads piece positions through `perception`)."""
from __future__ import annotations

import chess
import mujoco
import numpy as np

from . import scene
from .arm import Kin, Servo
from .geometry import DEFAULT, Layout, PIECE_NAMES
from .pieces import radius_at

TYPE_OF = PIECE_NAMES


def quat_to_mat(q):
    m = np.zeros(9)
    mujoco.mju_quat2Mat(m, np.asarray(q, float))
    return m.reshape(3, 3)


class SimWorld:
    def __init__(self, layout: Layout = DEFAULT, seed: int = 0, offset_frac: float = 0.25, cam_w=640, cam_h=360):
        self.L = layout
        self.rng = np.random.default_rng(seed)
        self.offset_frac = offset_frac
        self.m, self.meta = scene.build(layout, cam_w, cam_h)
        self.srv = Servo(self.m, self.meta)
        self.d = self.srv.d
        self.kin = Kin(self.m, self.meta)
        self.names = list(self.meta["piece_start"].keys())
        self.bid = {n: self.m.body(n).id for n in self.names}
        self.qadr = {n: self.m.joint(self.m.body(n).jntadr[0]).qposadr[0] for n in self.names}
        self.typ = {n: n.split("_")[1] for n in self.names}          # letter K Q R B N P
        self.white = {n: n[0] == "w" for n in self.names}
        self.btn_q = {w: self.m.joint(f"btn_{w}_j").qposadr[0] for w in "wb"}
        self.where = {}      # name -> ("sq", "e4") | ("tray", side, idx) | ("hand",)
        self.tray_next = [1, 1]
        self.scatter(offset_frac)
        self._ready_q = None
        self.pressed = {"w": 0, "b": 0}

    # ---- placement with random offsets ---------------------------------------------------------
    def put(self, name, xy, yaw=0.0, z=None):
        a = self.qadr[name]
        self.d.qpos[a:a + 3] = [xy[0], xy[1], (self.L.board_top if z is None else z) + 0.0005]
        h = yaw / 2
        self.d.qpos[a + 3:a + 7] = [np.cos(h), 0, 0, np.sin(h)]
        v = self.m.joint(self.m.body(name).jntadr[0]).dofadr[0]
        self.d.qvel[v:v + 6] = 0

    def scatter(self, frac):
        """(Re)place the start position: every piece at its square, offset uniformly within +-frac*square on each
        axis (board frame) and with a uniform random yaw."""
        self.where = {}
        placed = []
        for n, sq in self.meta["piece_start"].items():
            if sq is None:
                side = 0 if self.white[n] else 1
                xy = self.L.tray_slot(side, 0)[:2]
                self.where[n] = ("tray", side, 0)
                off = self.rng.uniform(-1, 1, 2) * frac * self.L.square * 0.5
                self.put(n, xy + off, self.rng.uniform(0, 2 * np.pi))
            else:
                c = self.L.square_xy(sq)
                th = np.deg2rad(self.L.yaw_deg)
                R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
                xy = None
                for _ in range(200):          # rejection-sample: bases may not overlap (>= 2 mm gap)
                    off = self.rng.uniform(-1, 1, 2) * frac * self.L.square
                    cand = c + R @ off
                    rad = radius_at(PIECE_NAMES[n.split("_")[1]], 0.002, self.L.piece_scale)
                    if all(np.linalg.norm(cand - q) >= rad + r2 + 0.002 for q, r2 in placed):
                        xy = cand
                        break
                if xy is None:
                    xy = c
                self.put(n, xy, self.rng.uniform(0, 2 * np.pi))
                placed.append((xy, radius_at(PIECE_NAMES[n.split("_")[1]], 0.002, self.L.piece_scale)))
                self.where[n] = ("sq", sq)
        mujoco.mj_forward(self.m, self.d)
        for _ in range(250):
            mujoco.mj_step(self.m, self.d)

    # ---- truth ---------------------------------------------------------------------------------
    def pos(self, n):
        return self.d.xpos[self.bid[n]].copy()

    def mat(self, n):
        return self.d.xmat[self.bid[n]].reshape(3, 3).copy()

    def tilt_deg(self, n):
        return float(np.degrees(np.arccos(np.clip(self.mat(n)[2, 2], -1, 1))))

    def snapshot(self):
        return {n: (self.pos(n), self.tilt_deg(n)) for n in self.names}

    def truth_squares(self):
        """{square: piece name} from ground truth (pieces resting on the board)."""
        out = {}
        for n in self.names:
            p = self.pos(n)
            if p[2] < self.L.board_top - 0.004 or p[2] > self.L.board_top + 0.02:
                continue
            sq = self.L.square_of_xy(p[:2])
            if sq:
                out[sq] = n
        return out

    def knocked(self, before, allowed):
        """Pieces (not in `allowed`) displaced > 5 mm or tilted > 10 deg since `before`."""
        bad = []
        for n, (p0, t0) in before.items():
            if n in allowed:
                continue
            p, t = self.pos(n), self.tilt_deg(n)
            if np.linalg.norm(p[:2] - p0[:2]) > 0.005 or abs(p[2] - p0[2]) > 0.004 or t > 10.0:
                bad.append(n)
        return bad

    # ---- clock ---------------------------------------------------------------------------------
    def button_depth(self, who):
        return -float(self.d.qpos[self.btn_q[who]])

    # ---- helpers -------------------------------------------------------------------------------
    def piece_for_square(self, sq):
        return self.truth_squares().get(sq)
