"""A working chess clock (FIDE Laws of Chess, Article 6) for the sim (issue #101).

* `ChessClock` is the logic. It hooks the simulation clock (`world.clock.hooks`, one call per 50 Hz control tick), counts the side to move
  down in SIMULATION time, and registers a press ONLY from physics: the robot's gripper (any geom of an arm) is in contact with that
  side's button geom and the button has been pushed past `ACT_FRAC` of its travel. Release (below `REL_FRAC`) re-arms it. A press of the
  side to move stops its clock, adds the increment and starts the opponent's; a press of the other button does nothing; a push that
  never reaches the actuation depth (a missed press) leaves the clock running, as on a real clock. At 0 the side's flag falls.
* `add_display` (called from scene.build) puts a slanted display head behind the clock with two 4-digit seven-segment readouts built from
  small box geoms (visual only: no contacts, the planner's world is unchanged) and lamps (side to move, flag), plus a `clockcam` camera.
* `apply(model, row)` colours those geoms from a state row; `Trace` stores one row per frame (`ChessClock.row`) so `render_trace`
  replays the clock exactly."""
from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

ACT_FRAC, REL_FRAC = 0.60, 0.25            # actuation / release depth as a fraction of the button travel
ROW_N = 8                                   # row = [rem_w, rem_b, turn (0 stopped, 1 white, 2 black), flag_w, flag_b, depth_w, depth_b, presses]


@dataclass
class TimeControl:
    base: float = 1500.0                    # s per side (25 min)
    inc: float = 10.0                       # s added after every completed move (Fischer increment)


class ChessClock:
    def __init__(self, world, tc: TimeControl | None = None, start: str | None = "w"):
        self.w, self.tc = world, tc or TimeControl()
        m = world.m
        self.rem = {"w": float(self.tc.base), "b": float(self.tc.base)}
        self.turn = start                   # side whose time runs ('w' | 'b' | None = stopped)
        self.flag = {"w": False, "b": False}
        self.flag_t = {"w": None, "b": None}
        self.t_last = world.clock.t
        self.events = []                    # every contact-with-button episode: {t, side, max_depth_mm, registered, ...}
        self.n_presses = 0
        self._btn_g = {s: m.geom(f"btn_{s}_g").id for s in "wb"}
        self._arm = np.zeros(m.ngeom, bool)
        for rb in world.meta["robots"]:
            sub = {rb["base"]}
            for b in range(m.nbody):
                x = b
                while x > 0 and x not in sub:
                    x = m.body_parentid[x]
                if x in sub:
                    sub.add(b)
            self._arm |= np.isin(m.geom_bodyid, list(sub))
        self._armed = {"w": True, "b": True}
        self._cur = {"w": None, "b": None}   # open contact episode per button
        world.clock.hooks.append(self)
        world.chess_clock = self

    # -- per-tick -----------------------------------------------------------------------------------
    def __call__(self, srv):
        t = srv.clock.t
        dt, self.t_last = t - self.t_last, t
        if self.turn and dt > 0:
            s = self.turn
            self.rem[s] = max(0.0, self.rem[s] - dt)
            if self.rem[s] <= 0.0 and not self.flag[s]:
                self.flag[s], self.flag_t[s] = True, t
        m, d, L = self.w.m, self.w.d, self.w.L
        touch = {"w": False, "b": False}
        for i in range(d.ncon):
            c = d.contact[i]
            for s, g in self._btn_g.items():
                if (c.geom1 == g and self._arm[c.geom2]) or (c.geom2 == g and self._arm[c.geom1]):
                    touch[s] = True
        for s in "wb":
            depth = self.w.button_depth(s)
            ep = self._cur[s]
            if touch[s] and ep is None:
                ep = self._cur[s] = dict(t=round(t, 3), side=s, max_depth_mm=0.0, registered=False, running_side=self.turn)
                self.events.append(ep)
            if ep is not None:
                ep["max_depth_mm"] = max(ep["max_depth_mm"], round(depth * 1000, 2))
            if self._armed[s] and touch[s] and depth >= ACT_FRAC * L.button_travel:
                self._armed[s] = False
                self._press(s, t, ep)
            if depth < REL_FRAC * L.button_travel:
                self._armed[s] = True
                if not touch[s]:
                    self._cur[s] = None

    def _press(self, s, t, ep):
        ep["registered"] = True
        ep["t_press"] = round(t, 3)
        if self.turn == s:                  # the side to move stops its clock: increment, opponent starts
            if not self.flag[s]:
                self.rem[s] += self.tc.inc
            self.turn = "b" if s == "w" else "w"
            self.n_presses += 1
            ep["effect"] = "switch"
        else:
            ep["effect"] = "ignored (not this side's turn)"

    # -- state --------------------------------------------------------------------------------------
    def row(self):
        L = self.w.L
        return np.array([self.rem["w"], self.rem["b"], {None: 0, "w": 1, "b": 2}[self.turn], self.flag["w"], self.flag["b"],
                         self.w.button_depth("w"), self.w.button_depth("b"), self.n_presses], np.float32)

    def state(self):
        import copy
        return copy.deepcopy(dict(rem=self.rem, turn=self.turn, flag=self.flag, flag_t=self.flag_t, t_last=self.t_last, events=self.events,
                                  n=self.n_presses, armed=self._armed, tc=self.tc))

    def restore(self, st):
        import copy
        st = copy.deepcopy(st)
        self.rem, self.turn, self.flag, self.flag_t, self.t_last, self.events, self.n_presses, self._armed, self.tc = (
            st["rem"], st["turn"], st["flag"], st["flag_t"], self.w.clock.t, st["events"], st["n"], st["armed"], st["tc"])
        self._cur = {"w": None, "b": None}

    def summary(self):
        """Press statistics: contact episodes with a button vs presses that registered, and what each did."""
        ev = self.events
        reg = [e for e in ev if e["registered"]]
        return dict(episodes=len(ev), registered=len(reg), switches=sum(e.get("effect") == "switch" for e in reg),
                    ignored=sum(e.get("effect", "").startswith("ignored") for e in reg), missed=len(ev) - len(reg),
                    rem_w=self.rem["w"], rem_b=self.rem["b"], flag=dict(self.flag))


def fmt(sec):
    sec = int(np.ceil(max(sec, 0.0) - 1e-9))
    return f"{min(sec // 60, 99):02d}:{sec % 60:02d}"


# ------------------------------------------------------------------------------------------------ display
SEG = {  # a b c d e f g
    "0": "abcdef", "1": "bc", "2": "abdeg", "3": "abcdg", "4": "bcfg", "5": "acdfg", "6": "acdefg", "7": "abc", "8": "abcdefg", "9": "abcdfg"}
SEGS = "abcdefg"
WIDTH, DEPTH, RISE = 0.160, 0.040, 0.040      # head: along the clock's long axis, horizontal depth behind the body, rise (45 degree face)
DIGIT_W, DIGIT_H, THICK = 0.0108, 0.0230, 0.0024
PITCH = 0.0135
ON, OFF, WARN = (1.0, 0.52, 0.06, 1.0), (0.055, 0.028, 0.016, 1.0), (1.0, 0.10, 0.05, 1.0)
LAMP_OFF, GREEN, FLAGRED = (0.05, 0.10, 0.05, 1.0), (0.2, 1.0, 0.25, 1.0), (1.0, 0.05, 0.05, 1.0)
LOW_S = 60.0                                   # digits turn red below this


def frame(L):
    """Display frame in the world: origin O of the face centre, unit axes r (screen right), v (up the face), n (out of the face), the
    horizontal unit `p` pointing away from the board, and the face size (width, slant length)."""
    cx, cy = L.clock_center
    sx, sy, sz = L.clock_size
    yaw = np.deg2rad(L.clock_yaw_deg)
    a = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    p = np.array([-np.sin(yaw), np.cos(yaw), 0.0])
    if p[:2] @ (np.array([cx, cy]) - np.asarray(L.center)) < 0:
        p = -p
    z = np.array([0.0, 0.0, 1.0])
    hs = sy / 2
    r = np.cross(p, z)
    v = (p + z) / np.sqrt(2)
    n = (-p + z) / np.sqrt(2)
    O = np.array([cx, cy, 0.0]) + p * (hs + DEPTH / 2) + z * (sz + RISE / 2)
    return dict(O=O, r=r, v=v, n=n, p=p, a=a, z=z, w=WIDTH, s=np.hypot(DEPTH, RISE), hs=hs, sz=sz)


def _quat(x, y, zax):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.stack([x, y, zax], 1).flatten())
    return q


def add_display(spec, L):
    """Add the display head (wedge, plate, 2 x 30 segment/lamp geoms) and the `clockcam` camera to `spec`'s world."""
    W = spec.worldbody
    F = frame(L)
    O, r, v, n, p, a = (F[k] for k in "Orvnpa")
    cx, cy = L.clock_center
    sx, sy, sz = L.clock_size
    hs = sy / 2
    spec.add_material(name="m_clockhead", rgba=[0.07, 0.07, 0.08, 1], specular=0.6, shininess=0.7)
    spec.add_material(name="m_cklcd", rgba=[0.015, 0.02, 0.02, 1], specular=0.9, shininess=0.9)
    spec.add_material(name="m_ckled", rgba=[1, 1, 1, 1], emission=0.55)
    # wedge: triangle (p, z) = (hs, sz), (hs + D, sz), (hs + D, sz + R) extruded along the long axis
    C = np.array([cx, cy, 0.0])
    verts = []
    for k in (-1, 1):
        for dp, dz in ((0, 0), (DEPTH, 0), (DEPTH, RISE)):
            verts.append(C + a * k * WIDTH / 2 + p * (hs + dp) + np.array([0, 0, sz + dz]))
    spec.add_mesh(name="clockhead", uservert=np.array(verts, float).flatten().tolist())
    W.add_geom(name="clock_head", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="clockhead", material="m_clockhead", contype=0, conaffinity=0)
    q = _quat(r, v, n)
    W.add_geom(name="clock_lcd_plate", type=mujoco.mjtGeom.mjGEOM_BOX, size=[WIDTH / 2 - 0.004, F["s"] / 2 - 0.004, 0.0004], pos=list(O + n * 0.0004),
               quat=list(q), material="m_cklcd", contype=0, conaffinity=0)
    # per side: which end of the clock is that colour's: the button's position along the reading axis
    for who in ("w", "b"):
        bp = np.append(L.button_xy(who == "w"), 0.0) - C
        s_c = float(np.sign(bp @ r) * WIDTH / 4)          # each colour's readout on the half of the face nearer its button
        pan = lambda s_, v_: O + n * 0.0011 + r * (s_c + s_) + v * v_
        t = THICK
        hl, vl = DIGIT_W / 2 - 0.7 * t, DIGIT_H / 4 - 0.55 * t
        offs = (-2.0 * PITCH - 0.001, -1.0 * PITCH - 0.001, +1.0 * PITCH + 0.001, +2.0 * PITCH + 0.001)
        for i, so in enumerate(offs):
            for sg in SEGS:
                cxs, cys = so, -0.003
                pos, half = {
                    "a": ((0, DIGIT_H / 2 - t / 2), (hl, t / 2)), "g": ((0, 0), (hl, t / 2)), "d": ((0, -DIGIT_H / 2 + t / 2), (hl, t / 2)),
                    "f": ((-DIGIT_W / 2 + t / 2, DIGIT_H / 4), (t / 2, vl)), "b": ((DIGIT_W / 2 - t / 2, DIGIT_H / 4), (t / 2, vl)),
                    "e": ((-DIGIT_W / 2 + t / 2, -DIGIT_H / 4), (t / 2, vl)), "c": ((DIGIT_W / 2 - t / 2, -DIGIT_H / 4), (t / 2, vl))}[sg]
                W.add_geom(name=f"ck_{who}_{i}_{sg}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[half[0], half[1], 0.0003], pos=list(pan(cxs + pos[0], cys + pos[1])),
                           quat=list(q), material="m_ckled", rgba=list(OFF), contype=0, conaffinity=0)
        for j, dy in enumerate((-0.005, 0.005)):
            W.add_geom(name=f"ck_{who}_colon{j}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.0014, 0.0014, 0.0003], pos=list(pan(0.0, -0.003 + dy)),
                       quat=list(q), material="m_ckled", rgba=list(OFF), contype=0, conaffinity=0)
        vl_ = 0.0215
        sw = 1.0 if who == "w" else 0.03
        W.add_geom(name=f"ck_{who}_swatch", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.0045, 0.0004, 0], pos=list(pan(-0.026, vl_)), quat=list(q),
                   rgba=[sw, sw, sw, 1], contype=0, conaffinity=0)
        W.add_geom(name=f"ck_{who}_turn", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.0035, 0.0004, 0], pos=list(pan(0.0, vl_)), quat=list(q),
                   material="m_ckled", rgba=list(LAMP_OFF), contype=0, conaffinity=0)
        W.add_geom(name=f"ck_{who}_flag", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.0060, 0.0035, 0.0003], pos=list(pan(+0.026, vl_)), quat=list(q),
                   material="m_ckled", rgba=list(LAMP_OFF), contype=0, conaffinity=0)
    # close-up camera from the board side: the clock head fills the frame
    eye = O + n * 0.27 + v * 0.02
    look = O
    zc = eye - look
    zc /= np.linalg.norm(zc)
    xc = np.cross([0, 0, 1], zc)
    xc /= np.linalg.norm(xc)
    yc = np.cross(zc, xc)
    qc = np.zeros(4)
    mujoco.mju_mat2Quat(qc, np.stack([xc, yc, zc], 1).flatten())
    W.add_camera(name="clockcam", pos=list(eye), quat=list(qc), fovy=32)


class Display:
    """Colours the display geoms of a compiled model from state rows."""

    def __init__(self, model):
        self.m = model
        self.g = {}
        for who in "wb":
            self.g[who] = dict(seg=[[model.geom(f"ck_{who}_{i}_{s}").id for s in SEGS] for i in range(4)],
                               colon=[model.geom(f"ck_{who}_colon{j}").id for j in range(2)],
                               turn=model.geom(f"ck_{who}_turn").id, flag=model.geom(f"ck_{who}_flag").id)

    def apply(self, row):
        m = self.m
        rem = {"w": row[0], "b": row[1]}
        turn, flag = int(row[2]), {"w": bool(row[3]), "b": bool(row[4])}
        for k, who in enumerate("wb"):
            G = self.g[who]
            txt = fmt(rem[who]).replace(":", "")
            col = WARN if (flag[who] or rem[who] < LOW_S) else ON
            for i, ch in enumerate(txt):
                on = SEG[ch]
                for sg, gid in zip(SEGS, G["seg"][i]):
                    m.geom_rgba[gid] = col if sg in on else OFF
            blink = True if turn != k + 1 else (int(rem[who] * 2) % 2 == 0)       # the running side's colon blinks (1 Hz)
            for gid in G["colon"]:
                m.geom_rgba[gid] = col if blink else OFF
            m.geom_rgba[G["turn"]] = GREEN if turn == k + 1 else LAMP_OFF
            m.geom_rgba[G["flag"]] = FLAGRED if flag[who] else LAMP_OFF
