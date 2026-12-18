"""Teleop game, the simulation half: the long arm on a 42 mm board in OUR MuJoCo scene, driven by held inputs.

The player moves a TARGET (tool-centre-point position, jaw heading, approach tilt) with held keys or sticks; every
control tick (10 ms) the repo's damped-least-squares IK (arm.Kin.solve, seeded from the last solution) turns the target
into joint angles, the command is rate-limited (the position actuators are stiff: a jump would fling pieces) and the
physics steps 5 x 2 ms. A small game sits on top: move the highlighted piece to the highlighted square; time,
placement error and knocked pieces are scored.

SIM ONLY: nothing here talks to a real arm. The model is main's long arm (with main's shoulder-spring tendon and the
sim's stiff servos), not the rig's spring-free arm, and the board is `layout_for(0.042)`, not the rig's measured board.
"""
from __future__ import annotations

import math
import os
import time

import mujoco
import numpy as np

os.environ.setdefault("IK_LIFT_FLOOR_DEG", "-50")     # the rig's spring-free shoulder floor (2026-12-06), not main's spring70 -7 deg: read by scene.apply_joint_limits

from ik_chess import arm as A  # noqa: E402
from ik_chess import geometry as G
from ik_chess import scene

CTRL_DT = 0.01                      # s per control tick (5 physics steps)
FAST = dict(v=0.12, yaw=1.6, tilt=45.0)      # m/s, rad/s, deg/s at full stick
SLOW = dict(v=0.03, yaw=0.5, tilt=15.0)      # precision mode (Shift / left bumper)
QDOT_MAX = 2.2                      # rad/s: the commanded arm joints never move faster (the real STS3215 does ~5)
GRIP_RATE = 3.0                     # rad/s of jaw command
DEADMAN_S = 0.3                     # no input message for this long: the motion inputs read as zero (the grip state stays)
TILT_LIM = 50.0                     # deg, approach tilt range
HOVER_DZ = 0.085                    # m above the board top: the home / start hover height of the tool point
POS_TOL, TILT_TOL, YAW_TOL = 2.0e-3, 2.0, 0.05     # IK acceptance: m, deg, rad
SETTLE_S = 0.35                     # a released piece must rest this long before the game judges it
WIN_MM = 12.0                       # placement error that still counts as on the square (42 mm squares)
KNOCK_MM, KNOCK_DEG = 5.0, 15.0     # another piece moved / tilted this much: a knock
OPENING = ["e2e4", "g1f3", "f1c4", "d2d3", "b1c3", "c1g5", "h2h3", "e7e5", "b8c6", "g8f6"]
# White's Italian set-up (the far side: comfortable gripper-down reach), then three of Black's replies next to the
# arm: rank 7/8 needs the shoulder near its -50 deg floor and a tilted approach, the hard part on the real arm too.
PIECE_WORD = {"P": "pawn", "N": "knight", "B": "bishop", "R": "rook", "Q": "queen", "K": "king"}


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _tilt_deg(q_wxyz):
    w, x, y, z = q_wxyz
    return float(np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1))))


class TeleopSim:
    def __init__(self, square=0.042, arm="long", opening=OPENING):
        self.L = G.layout_for(square, arm=arm)
        self.m, self.meta = scene.build(self.L, arm=arm)
        self.d = mujoco.MjData(self.m)
        self.rb = self.meta["robots"][0]
        self.kin = A.Kin(self.m, self.meta, 0)
        self.nsub = max(1, round(CTRL_DT / self.m.opt.timestep))
        self.act, self.qa = list(self.rb["act"]), list(self.rb["qadr"])
        self.pan_xy = np.asarray(self.kin.pan_xy, float)
        mujoco.mj_forward(self.m, self.d)
        # board: square centres (world xy) and the playing surface height
        self.sq, tops = {}, []
        for g in range(self.m.ngeom):
            nm = mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
            if nm.startswith("sq_") and len(nm) == 5:
                self.sq[nm[3:]] = self.d.geom_xpos[g][:2].copy()
                tops.append(self.d.geom_xpos[g][2] + self.m.geom_size[g][2])
        self.board_top = float(max(tops))
        # pieces: body ids, their geoms, the jaw geoms (contact tests)
        self.piece_body = {n: self.m.body(n).id for n in self.meta["piece_start"]}
        self.body_piece = {b: n for n, b in self.piece_body.items()}
        jaw_bodies = {self.rb["gbody"], self.rb["jbody"]}
        self.jaw_geoms = {g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] in jaw_bodies and (self.m.geom_contype[g] or self.m.geom_conaffinity[g])}
        self.piece_dof = {n: int(self.m.jnt_dofadr[self.m.body_jntadr[b]]) for n, b in self.piece_body.items()}
        self._gap_table()
        self.g_open = float(np.clip(self.g_for_gap(0.040), -0.17, 1.70))       # 40 mm between the pads: wider than any piece here
        self.g_close = -0.17
        # The model's tool site sits ON the fixed pad's face (gripper frame x = -7.9 mm; the moving pad opens toward +x).
        # The player steers the GRIP POINT instead: where a piece's axis should be, a typical piece radius + 2.5 mm off
        # the fixed pad, so a piece under the marker sits between the jaws and closing barely pushes it.
        from ik_chess import pieces as PC
        from ik_chess.geometry import PIECE_NAMES
        radii = []
        for typ in PIECE_NAMES.values():
            pts = np.array(PC.profile_points(typ, self.L.piece_scale, self.L.piece_set))
            radii.append(float(np.interp(0.45 * pts[-1, 0], pts[:, 0], pts[:, 1])))
        self.grip_off = np.array([float(np.median(radii)) + 0.0025, 0.0, 0.0])   # gripper body frame, from the site
        self.z_min = self.board_top + self._tip_below_tcp() + 0.002             # the fingertips stay 2 mm above the board
        self.z_max = self.board_top + 0.26
        self.opening = list(opening)
        self.inp = dict(mv=np.zeros(3), yaw=0.0, tilt=0.0, grip=False, slow=False)
        self.last_input_t = -1e9
        self.reset()

    # ---- geometry helpers ----------------------------------------------------------------------
    def _gap_table(self):
        d = mujoco.MjData(self.m)
        jb, gb = self.rb["jbody"], self.rb["gbody"]
        P = np.array([-0.01229, -0.07917, -0.00016])          # the moving pad's centre in the jaw body (motion.py _gap_tab)
        self._ga = np.linspace(-0.17, 1.74, 120)
        gg = []
        for g in self._ga:
            d.qpos[self.qa[5]] = g
            mujoco.mj_kinematics(self.m, d)
            pad = d.xpos[jb] + d.xmat[jb].reshape(3, 3) @ P
            gg.append((d.xmat[gb].reshape(3, 3).T @ (pad - d.xpos[gb]))[0] + 0.0079)
        self._gg = np.array(gg)

    def g_for_gap(self, gap):
        return float(np.interp(gap, self._gg, self._ga))

    def _tip_below_tcp(self):
        """How far the lowest jaw point sits below the tool point with the approach axis vertical (m)."""
        q, perr, _, _ = self.solve_multi(np.array([self.pan_xy[0], self.pan_xy[1] + 0.25, self.board_top + 0.10]), 0.0, 0.0)
        d = mujoco.MjData(self.m)
        d.qpos[self.qa[:5]] = q
        d.qpos[self.qa[5]] = self.g_for_gap(0.040)
        mujoco.mj_kinematics(self.m, d)
        tcp_z = d.site_xpos[self.rb["site"]][2]
        low = min(float(self._geom_low(d, g)) for g in self.jaw_geoms)
        return max(0.0, tcp_z - low)

    def _geom_low(self, d, g):
        """Lowest world z of a geom's local axis-aligned box (its aabb in the geom frame)."""
        c, h = self.m.geom_aabb[g][:3], self.m.geom_aabb[g][3:]
        R = d.geom_xmat[g].reshape(3, 3)
        corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * h + c
        return (d.geom_xpos[g] + corners @ R.T)[:, 2].min()

    def solve(self, p, yaw, tilt, seed, iters=12):
        q, perr, terr, yerr = self.kin.solve(p, yaw, tilt, seed, iters=iters)
        return q, perr, terr, abs(yerr)

    SEEDS = [np.array([0.0, lf, el, wr, 1.57]) for lf in (-0.6, -0.2, 0.2, 0.6) for el in (0.4, 0.9, 1.4) for wr in (0.6, 1.2)]

    def solve_multi(self, p, yaw, tilt, extra=()):
        """Best of many seeds (start pose, home): the per-tick solve is seeded from the last solution instead."""
        best = None
        for s in list(extra) + self.SEEDS:
            r = self.solve(p, yaw, tilt, np.asarray(s, float), iters=60)
            if best is None or r[1] * 1000 + r[2] + 20 * r[3] < best[1] * 1000 + best[2] + 20 * best[3]:
                best = r
        return best

    def grip_point_of(self, q):
        p_site, R = self.kin.fk(q)
        return p_site + R @ self.grip_off, R

    def solve_grip(self, c, yaw, tilt, seed, iters=10, multi=False):
        """IK for the GRIP POINT c: the site target is c minus the offset turned by the gripper's orientation, refined
        twice (the orientation depends on the solution). -> (q, grip point error m, tilt err deg, yaw err rad)."""
        R = self.grip_point_of(seed)[1]
        for _ in range(3):
            site_t = c - R @ self.grip_off
            q, perr, terr, yerr = self.solve_multi(site_t, yaw, tilt, extra=[seed]) if multi else self.solve(site_t, yaw, tilt, seed, iters=iters)
            cp, R = self.grip_point_of(q)
            err = float(np.linalg.norm(cp - c))
            if err < POS_TOL * 0.25:
                break
            seed, multi = q, False
        return q, err, terr, yerr

    def tcp(self):
        """The live grip point (world)."""
        return self.d.site_xpos[self.rb["site"]] + self.d.xmat[self.rb["gbody"]].reshape(3, 3) @ self.grip_off

    # ---- world reset ---------------------------------------------------------------------------
    def _hover_target(self):
        c = np.asarray(self.L.center, float)
        near = c + (self.pan_xy - c) * 0.25            # about 1.5 squares from the board centre toward the arm (rank 6 here):
        return np.array([near[0], near[1], self.board_top + HOVER_DZ]), 0.0, 0.0     # the arm's own back rank needs lift < -50 deg gripper-down

    def reset(self):
        mujoco.mj_resetData(self.m, self.d)
        p, yaw, tilt = self._hover_target()
        q0 = self.solve_multi(p, yaw, tilt)[0]
        q, perr, terr, yerr = self.solve_grip(p, yaw, tilt, q0, multi=True)
        if perr > POS_TOL or terr > TILT_TOL or yerr > YAW_TOL:
            raise RuntimeError(f"no start pose: IK residual {perr * 1000:.1f} mm, {terr:.1f} deg, {yerr:.2f} rad")
        self.target_p, self.target_yaw, self.target_tilt = p.copy(), yaw, tilt
        self.home = (p.copy(), yaw, tilt, q.copy())
        self.q_target, self.qcmd = q.copy(), q.copy()
        self.gcmd = self.g_open
        self.d.qpos[self.qa[:5]] = q
        self.d.qpos[self.qa[5]] = self.g_open
        self.d.ctrl[self.act[:5]] = q
        self.d.ctrl[self.act[5]] = self.g_open
        mujoco.mj_forward(self.m, self.d)
        self.inp = dict(mv=np.zeros(3), yaw=0.0, tilt=0.0, grip=False, slow=False)
        self.reach_ok, self.reach_why = True, ""
        self.autopilot = None
        self.events = []
        self.glitches = 0
        self._game_reset()

    # ---- input ---------------------------------------------------------------------------------
    def set_input(self, msg, now=None):
        mv = np.clip(np.asarray(msg.get("mv", [0, 0, 0]), float)[:3], -1, 1)
        h = np.linalg.norm(mv[:2])
        if h > 1:
            mv[:2] /= h
        self.inp = dict(mv=mv, yaw=float(np.clip(msg.get("yaw", 0), -1, 1)), tilt=float(np.clip(msg.get("tilt", 0), -1, 1)),
                        grip=bool(msg.get("grip", False)), slow=bool(msg.get("slow", False)))
        if np.any(np.abs(mv) > 0.05) or abs(self.inp["yaw"]) > 0.05 or abs(self.inp["tilt"]) > 0.05:
            self.autopilot = None                       # the player takes over
        self.last_input_t = time.monotonic() if now is None else now

    def action(self, a):
        if a == "reset":
            self.reset()
            self.events.append("World reset")
        elif a == "home":
            hp, hy, ht, _ = self.home
            self.autopilot = (hp.copy(), hy, ht)
        elif a == "next":
            self._next_mission(skipped=True)
        elif a == "free":
            self.game["mode"] = "free" if self.game["mode"] == "mission" else "mission"
            self._mission_start()

    # ---- the control tick ------------------------------------------------------------------------
    def _accept(self, p, yaw, tilt):
        """Try a target; on success it becomes the new target (and the IK's next seed)."""
        p = p.copy()
        p[2] = float(np.clip(p[2], self.z_min, self.z_max))
        q, perr, terr, yerr = self.solve_grip(p, yaw, tilt, self.q_target)
        if perr < POS_TOL and terr < TILT_TOL and yerr < YAW_TOL:
            self.target_p, self.target_yaw, self.target_tilt, self.q_target = p, yaw, tilt, q
            return True
        return False

    def tick(self, now=None):
        now = time.monotonic() if now is None else now
        live = now - self.last_input_t < DEADMAN_S
        inp = self.inp if live else dict(mv=np.zeros(3), yaw=0.0, tilt=0.0, grip=self.inp["grip"], slow=self.inp["slow"])
        sp = SLOW if inp["slow"] else FAST
        dt = CTRL_DT
        dp = inp["mv"] * sp["v"] * dt
        dyaw = inp["yaw"] * sp["yaw"] * dt
        dtilt = inp["tilt"] * sp["tilt"] * dt
        if self.autopilot is not None:                  # home: straight up first, then across (never a low sweep)
            gp, gy, gt = self.autopilot
            dz = gp[2] - self.target_p[2]
            step = FAST["v"] * dt
            if abs(dz) > 0.004 and dz > 0:
                dp = np.array([0.0, 0.0, min(step, dz)])
            else:
                e = gp - self.target_p
                n = np.linalg.norm(e)
                dp = e if n < step else e / n * step
            dyaw = float(np.clip(_wrap(gy - self.target_yaw), -FAST["yaw"] * dt, FAST["yaw"] * dt))
            dtilt = float(np.clip(gt - self.target_tilt, -FAST["tilt"] * dt, FAST["tilt"] * dt))
            if np.linalg.norm(gp - self.target_p) < 1e-3 and abs(_wrap(gy - self.target_yaw)) < 0.01 and abs(gt - self.target_tilt) < 0.2:
                self.autopilot = None
        moving = np.any(np.abs(dp) > 1e-9) or abs(dyaw) > 1e-9 or abs(dtilt) > 1e-9
        if moving:
            yaw = _wrap(self.target_yaw + dyaw)
            tilt = float(np.clip(self.target_tilt + dtilt, -TILT_LIM, TILT_LIM))
            p = self.target_p + dp
            ok = self._accept(p, yaw, tilt)
            if not ok:                                  # at the edge of reach: keep the parts of the move that still work, one at a time
                for part in ("xy", "z", "yaw", "tilt"):
                    tp, ty, tt = self.target_p.copy(), self.target_yaw, self.target_tilt
                    if part == "xy" and np.any(np.abs(dp[:2]) > 1e-9):
                        tp[:2] += dp[:2]
                    elif part == "z" and abs(dp[2]) > 1e-9:
                        tp[2] += dp[2]
                    elif part == "yaw" and abs(dyaw) > 1e-9:
                        ty = _wrap(ty + dyaw)
                    elif part == "tilt" and abs(dtilt) > 1e-9:
                        tt = float(np.clip(tt + dtilt, -TILT_LIM, TILT_LIM))
                    else:
                        continue
                    ok = self._accept(tp, ty, tt) or ok
            self.reach_ok = ok
            self.reach_why = "" if ok else "out of reach"
        else:
            self.reach_ok, self.reach_why = True, ""
        # rate-limited joint command toward the IK solution, and the gripper
        self.qcmd = self.qcmd + np.clip(self.q_target - self.qcmd, -QDOT_MAX * dt, QDOT_MAX * dt)
        gt_ = self.g_close if inp["grip"] else self.g_open
        self.gcmd += float(np.clip(gt_ - self.gcmd, -GRIP_RATE * dt, GRIP_RATE * dt))
        self.d.ctrl[self.act[:5]] = self.qcmd
        self.d.ctrl[self.act[5]] = self.gcmd
        for _ in range(self.nsub):
            mujoco.mj_step(self.m, self.d)
        if not np.all(np.isfinite(self.d.qpos)) or np.max(np.abs(self.d.qvel)) > 200:
            self.glitches += 1
            self.reset()
            self.events.append("Physics glitch: the world was reset")
            return
        self._game_tick()

    # ---- the game ------------------------------------------------------------------------------
    def _game_reset(self):
        self.board = {sq: n for n, sq in self.meta["piece_start"].items() if sq}
        self.game = dict(mode="mission", idx=0, results=[], score=0, msg="", t0=self.d.time, wall0=time.monotonic(),
                         settle=0.0, knocked=set(), done=False)
        self._mission_start()

    def _rest_poses(self):
        return {n: (self.d.xpos[b].copy(), _tilt_deg(self.d.xquat[b])) for n, b in self.piece_body.items()}

    def _mission_start(self):
        g = self.game
        g["ref"] = self._rest_poses()
        g["knocked"] = set()
        g["settle"] = 0.0
        g["wall0"] = time.monotonic()
        g["t0"] = self.d.time
        if g["mode"] != "mission" or g["idx"] >= len(self.opening):
            g["cur"] = None
            if g["mode"] == "mission":
                g["done"] = True
                g["msg"] = f"Opening complete! Score {g['score']}"
            return
        uci = self.opening[g["idx"]]
        frm, to = uci[:2], uci[2:4]
        piece = self.board.get(frm)
        g["cur"] = dict(uci=uci, frm=frm, to=to, piece=piece, word=PIECE_WORD.get(piece.split("_")[1], "piece") if piece else "?",
                        color="white" if piece and piece.startswith("w") else "black")
        g["msg"] = ""

    def _next_mission(self, skipped=False):
        g = self.game
        if g.get("cur") and skipped:
            c = g["cur"]
            g["results"].append(dict(uci=c["uci"], skipped=True, points=0))
            # the board keeps whatever the player did; the bookkeeping follows the plan so the next move still makes sense
            p = self.board.pop(c["frm"], None)
            if p:
                self.board[c["to"]] = p
            g["idx"] += 1
        self._mission_start()

    def _touching(self, body):
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            g1, g2 = c.geom1, c.geom2
            if (g1 in self.jaw_geoms and self.m.geom_bodyid[g2] == body) or (g2 in self.jaw_geoms and self.m.geom_bodyid[g1] == body):
                return True
        return False

    def holding(self):
        """The piece between the closed jaws, or None."""
        if self.gcmd > self.g_open - 0.05:
            return None
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            for ga, gb in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if ga in self.jaw_geoms:
                    n = self.body_piece.get(int(self.m.geom_bodyid[gb]))
                    if n:
                        return n
        return None

    def _game_tick(self):
        g = self.game
        cur = g.get("cur")
        if not cur or not cur["piece"]:
            return
        ref = g["ref"]
        for n, b in self.piece_body.items():                 # knocks: any OTHER piece moved or tipped since the move began
            if n == cur["piece"] or n in g["knocked"]:
                continue
            p0, t0 = ref[n]
            if np.linalg.norm(self.d.xpos[b][:2] - p0[:2]) * 1000 > KNOCK_MM or _tilt_deg(self.d.xquat[b]) - t0 > KNOCK_DEG:
                g["knocked"].add(n)
        b = self.piece_body[cur["piece"]]
        pos, tilt = self.d.xpos[b], _tilt_deg(self.d.xquat[b])
        moved = np.linalg.norm(pos[:2] - ref[cur["piece"]][0][:2]) > 0.5 * self.L.square
        k = self.piece_dof[cur["piece"]]
        speed = float(np.linalg.norm(self.d.qvel[k:k + 3]))     # a free joint's first 3 dofs: linear velocity, world frame
        resting = speed < 0.01 and not self._touching(b) and self.gcmd > self.g_open - 0.1
        if moved and resting:
            g["settle"] += CTRL_DT
        else:
            g["settle"] = 0.0
        if tilt > 45 and resting:
            g["msg"] = f"The {cur['word']} fell over: stand it up again (or N to skip)"
        if g["settle"] < SETTLE_S:
            return
        err = float(np.linalg.norm(pos[:2] - self.sq[cur["to"]]) * 1000)
        if err <= WIN_MM and tilt < 10:
            secs = time.monotonic() - g["wall0"]
            kn = len(g["knocked"])
            pts = int(max(10, 100 - 2 * max(0.0, secs - 15) - 4 * max(0.0, err - 3)) - 25 * kn)
            g["results"].append(dict(uci=cur["uci"], secs=round(secs, 1), err_mm=round(err, 1), knocks=kn, points=pts))
            g["score"] += pts
            self.board.pop(cur["frm"], None)
            self.board[cur["to"]] = cur["piece"]
            g["idx"] += 1
            self.events.append(f"{cur['uci']}: {secs:.1f} s, {err:.1f} mm off centre{', ' + str(kn) + ' knocked' if kn else ''}: +{pts}")
            self._mission_start()
        else:
            near = min(self.sq, key=lambda s: np.linalg.norm(self.sq[s] - pos[:2]))
            if tilt >= 10:
                g["msg"] = f"The {cur['word']} is not standing upright"
            elif near != cur["to"]:
                g["msg"] = f"That's {near}: the {cur['word']} goes to {cur['to']}"
            else:
                g["msg"] = f"On {cur['to']} but {err:.0f} mm off centre: nudge it within {WIN_MM:.0f} mm"

    # ---- what the page needs -------------------------------------------------------------------
    def frame(self):
        """Binary frame: float32 [sim time, target x y z, flags, grip point x y z, qpos...] (flags: 1 reach ok, 2 grip closed,
        4 slow, 8 holding). HEADER = 8 numbers before qpos."""
        flags = (1 if self.reach_ok else 0) | (2 if self.inp["grip"] else 0) | (4 if self.inp["slow"] else 0) | (8 if self.holding() else 0)
        return np.concatenate([[self.d.time], self.target_p, [flags], self.tcp(), self.d.qpos]).astype(np.float32).tobytes()

    def status(self):
        g = self.game
        cur = g.get("cur")
        ev, self.events = self.events, []
        return dict(t="st", reach=self.reach_ok, why=self.reach_why, target=[round(float(v), 4) for v in self.target_p],
                    yaw=round(math.degrees(self.target_yaw), 1), tilt=round(self.target_tilt, 1), grip=self.inp["grip"],
                    holding=self.holding(), mode=g["mode"], idx=g["idx"], n=len(self.opening), cur=cur, msg=g["msg"],
                    knocks=len(g.get("knocked", ())), elapsed=round(time.monotonic() - g["wall0"], 1), score=g["score"],
                    results=g["results"][-12:], done=g.get("done", False), events=ev, glitches=self.glitches,
                    tcp=[round(float(v), 4) for v in self.tcp()])
