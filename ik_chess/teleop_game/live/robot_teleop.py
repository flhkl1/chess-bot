#!/usr/bin/env python3
"""Live teleop of the REAL long arm, for the browser game (ik_chess/teleop_game/live, 2026-12-06). Runs on the robot PC under
scripts/long_arm/ik_py.sh (the ik-real venv), started by bridge.py, which talks WebRTC to the operator's browser.

  stdin : JSON lines from the browser: {"t":"in", mv:[x,y,z] (board frame, -1..1), yaw, tilt (-1..1), grip (bool), slow (bool)}
          at ~30 Hz, and commands: estop, resume, ready, view, quality, night, ping, bye; the bridge adds "lost" when the browser goes.
  stdout: framed messages for the bridge: b"S" + u32 length + status JSON, b"J" + u32 length + camera frame. Everything else that
          prints (this script and the runner's modules) goes to stderr: the bridge passes it to the chessbot log.

Safety. Nobody needs to stand at the robot (user, 2026-12-06): the operator watches the three cameras.
  * The panel's arm lock (flock on $XDG_RUNTIME_DIR/ik_long_arm.lock) and the camera lock (camlock) are held for the session.
  * Jack's LeRobotDriver: connect() never drops torque, and LeRobot clamps every command to max_relative_target_deg (6) of the present position.
  * Every command passes the runner's own command_ok (joint limits with margin, workspace box) plus a board floor: the fingertips
    stay >= 2 mm above the board. Joint steps are capped at half the rig's measured joint speeds; the gripper point moves at most
    4 cm/s (1.2 cm/s in precision mode).
  * Deadman: no input for 0.3 s = no motion (the jaws keep their state, so a held piece is not dropped).
  * A joint that cannot follow (|commanded - measured| > track_tol_deg for track_time_s) freezes the arm where it is: the operator backs off.
  * E-stop (Esc in the browser, Ctrl-C / stop through chessbot) freezes the arm where it is. Torque stays on: the spring-free arm would fall.
  * The browser gone (link lost, tab closed): the arm holds where it is and this program ends (as after any runner abort), so a new
    connection can take the arm at once. H (the ready pose) is always an explicit operator command.
--dry: reads the arm and streams the cameras, never commands a servo (the commanded pose is simulated).
"""
from __future__ import annotations

import argparse
import fcntl
import json
import math
import os
import queue
import signal
import struct
import sys
import threading
import time
from pathlib import Path

# The framed protocol owns the real stdout; everything else that prints (here, LeRobot, the runner) goes to stderr.
_OUT = os.fdopen(os.dup(1), "wb", buffering=0)
os.dup2(2, 1)
sys.stdout = sys.stderr

import numpy as np  # noqa: E402

REPO = Path.home() / "Desktop/chess/chess-bot-long-arm"
os.chdir(REPO)
sys.path.insert(0, "ik_chess")
from real import paths  # noqa: E402,F401  (the runner's import paths: src/, third_party)

CAMS = ("overhead", "diagonal", "wrist")
HZ = 30.0
DEADMAN_S = 0.3
FAST = dict(v=0.040, yaw=0.8, tilt=25.0)      # m/s, rad/s, deg/s
SLOW = dict(v=0.012, yaw=0.25, tilt=8.0)
GRIP_RATE = 0.8                               # rad/s
TILT_LIM = 50.0
POS_TOL, TILT_TOL, YAW_TOL = 2.0e-3, 2.0, 0.05
SAFE_UP = 0.09                                # m above the board: the retreat's first leg
AUTO_TILT_DPS, LEVEL_DPS = 30.0, 12.0          # the tilt leans by itself to keep reaching (deg/s), and eases back toward the preferred tilt
CORR_GAIN, CORR_MAX = 0.05, math.radians(4.0)
HOLD_RELEASE = math.radians(3.0)               # a stop keeps the last command unless the arm lags it by more (then goal := present, to stop a push)
BODY_CLEAR = 0.001                             # the lowest point of the hand (jaws, wrist housing, camera) stays this far above the board top   # steady-state correction: per tick, while the command is still; bound
CONTACT_RAD = math.radians(6.0)               # the jaw this far behind its close command AND not moving for 3 ticks = it met something
# The night view (dark room, 2026-12-06, night_probe.py). Wrist: manual 1 s exposure at full gain, about 1 picture a second, the
# board at a mean of ~40/255. Overhead (C920): its longest exposure (0.2 s) at full gain; it drops to 4 frames a second by itself and
# a frame sits at ~4/255, pure noise alone, but ~16 averaged show the squares and cables. The side camera (N60) is left out: it
# keeps 30 frames a second whatever the exposure (at most 1/30 s of light) and saw ~0.4/255.
NIGHT = {"wrist": {"auto": 1.0, "exp": 10000.0, "gain": 255.0}, "overhead": {"auto": 1.0, "exp": 2047.0, "gain": 255.0}}
NIGHT_STACK = 16                               # the overhead's night picture: running mean of its last 16 frames (4 s)
# The night cameras' own settings while the night view is on, per camera. The wrist is not in camera_color.json, so nothing else
# re-locks it: a run that dies in the night view leaves this file, and the next run puts the settings back (/run/user is cleared
# at reboot, like the cameras).
NIGHT_SAVED = Path(os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}") / "teleop_wrist_night.json"


def night_look(rgb):
    """The night view's picture: grey-world colour balance (the dark room's light is strongly blue), then a stretch that puts
    the brightest 0.5 % at 235. Both gains are capped, so a black frame stays dark noise instead of a grey smear."""
    f = rgb.astype(np.float32)
    m = f.reshape(-1, 3).mean(0) + 1.0
    f *= np.clip(m.mean() / m, 0.5, 3.0)
    f *= min(235.0 / max(float(np.percentile(f[::4, ::4], 99.5)), 1.0), 8.0)
    return np.clip(f, 0, 255).astype(np.uint8)


def night_gray(rgb):
    """The overhead's night picture: grey (colour at ~4/255 is only noise), stretched from the darkest 1 % to the brightest 0.3 %.
    A lit room (the brightest part above 200) passes through as it is: overexposed, but not stretched into black."""
    f = rgb.astype(np.float32)
    g = f.mean(2)
    lo, hi = np.percentile(g[::4, ::4], (1.0, 99.7))
    if hi > 200.0:
        return np.clip(f, 0, 255).astype(np.uint8)
    g = np.clip((g - lo) / max(hi - lo, 2.0), 0.0, 1.0) ** 0.6 * 235.0
    return np.repeat(g.astype(np.uint8)[..., None], 3, axis=2)

_out_mu = threading.Lock()


def emit(kind: bytes, payload: bytes):
    with _out_mu:
        _OUT.write(kind + struct.pack(">I", len(payload)) + payload)


def send(obj):
    emit(b"S", json.dumps(obj, separators=(",", ":")).encode())


def log(*a):
    msg = " ".join(str(x) for x in a)
    print(msg, file=sys.stderr, flush=True)
    try:
        send({"t": "log", "msg": msg[:400]})
    except Exception:            # noqa: BLE001  (the pipe is gone: the bridge has ended)
        pass


def connect_keep_goals(drv):
    """The driver's connect() without its goal := present when every servo already has torque on. That write lets the arm sag
    one steady-state step under gravity: with a hold at every connect, stop and exit, an evening of sessions lowered the arm
    20 mm. A servo with torque off still gets the driver's own path (goal = present before torque comes on: no jump)."""
    r = drv.robot
    r.bus.connect()
    if not r.is_calibrated:
        r.bus.disconnect(disable_torque=False)
        raise RuntimeError("the servos' calibration does not match the LeRobot calibration file: run lerobot-calibrate")
    on = {m: int(v) for m, v in r.bus.sync_read("Torque_Enable", normalize=False, num_retry=3).items()}
    if on and all(on.values()):
        drv.connected = True
        return True
    r.bus.disconnect(disable_torque=False)
    drv.connect()
    return False


def take_arm_lock():
    """The same flock the panel and scripts/long_arm/ik.sh take: one arm program at a time."""
    d = os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}"
    p = Path(d if Path(d).is_dir() else "/tmp") / "ik_long_arm.lock"
    fd = os.open(p, os.O_WRONLY | os.O_CREAT, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(fd)
        return None, p
    return fd, p


def arm_lock_holders(p):
    """This user's processes with the arm lock file open, the run itself first (a holder that is not the parent of another holder,
    e.g. run_real.py under its cl.sh wrapper): [(pid, 'run_real.py pick', seconds running)]. Read-only (/proc); other users'
    processes can't be seen and are left out."""
    target, out = os.path.realpath(p), []
    try:
        tck, up = os.sysconf("SC_CLK_TCK"), float(Path("/proc/uptime").read_text().split()[0])
    except (OSError, ValueError):
        return out
    for d in Path("/proc").iterdir():
        if not d.name.isdigit() or int(d.name) == os.getpid():
            continue
        try:
            if not any(os.readlink(f) == target for f in (d / "fd").iterdir()):
                continue
            argv = [x for x in (d / "cmdline").read_bytes().decode(errors="replace").split("\0") if x]
            st = (d / "stat").read_text().rsplit(")", 1)[1].split()
            ppid, start = int(st[1]), int(st[19]) / tck
        except (OSError, ValueError, IndexError):
            continue
        name = Path(argv[0]).name if argv else "?"
        for i, x in enumerate(argv):
            if x.endswith((".py", ".sh")):
                nxt = argv[i + 1] if i + 1 < len(argv) and not argv[i + 1].startswith("-") else ""
                name = f"{Path(x).name} {nxt}".strip()
                break
        out.append((int(d.name), ppid, name, max(0.0, up - start)))
    parents = {r[1] for r in out}
    return [(pid, name, age) for pid, _, name, age in sorted(out, key=lambda r: (r[0] in parents, r[0]))]


def arm_busy_why(p):
    """The refusal shown on the page when another program holds the arm lock, naming it when this user runs it (2026-12-06:
    a closed-loop pick held the arm and the page said only 'stop it first', which is wrong advice for someone else's run)."""
    h = arm_lock_holders(p)
    if not h:
        return "The arm is in use by another program (a panel job or a run). Connect again when it ends, or stop it if it is yours."
    pid, name, age = h[0]
    run = f"{age:.0f} s" if age < 120 else f"{age / 60:.0f} min"
    return f"The arm is in use by another program: {name} (pid {pid}, running {run}). Connect again when it ends, or stop it if it is yours."


class Teleop:
    def __init__(self, a):
        self.a, self.dry = a, a.dry
        self.mu = threading.Lock()
        self.inp, self.inp_t = {}, -1e9
        self.cmds: queue.Queue = queue.Queue()
        self.estopped, self.frozen_why, self.lost_at = False, None, None
        self.main_cam, self.quality = "overhead", 1
        self.night_req = self.night_on = False
        self._night_acc, self._night_q = {}, {}     # per night camera: (running picture, frames in it); the command at the last one
        self.stop = threading.Event()
        self.loop_ms, self.load, self.temp = 0.0, None, None
        self.state, self.why = "starting", ""
        self.light = {}
        self.pref_tilt = 0.0                      # the tilt the gripper eases back to: the user's own last tilt, else straight down

    # ---------------------------------------------------------------- setup
    def build(self):
        from real.cli import load as load_cfg
        from real.session import DRY, FULL, Session
        from real.safety import EStop
        from ik_chess import arm as _arm
        ns = argparse.Namespace(config=self.a.config, board_model=None, robot_color=None, port=None, record=None,
                                execute=not self.dry, hover=False, allow_nominal_board=False)
        self.cfg, self.bm = load_cfg(ns)
        log("teleop: building the arm model (the runner's twin) ...")
        t0 = time.time()
        self.estop = EStop(flag_file=Path("/nonexistent/teleop_estop"), use_keyboard=False, use_signal=False)
        from real.driver import LeRobotDriver, Units
        units = Units.from_config(self.cfg)
        hw = units.joint_limits_rad()
        self.driver = LeRobotDriver(self.cfg, units)          # a dry run only reads: connect() sets goal = present, nothing moves
        kept = connect_keep_goals(self.driver)
        log(f"teleop: arm connected ({'DRY: nothing will be commanded' if self.dry else 'LIVE'}; "
            f"{'the servos keep their goals' if kept else 'a servo had torque off: goals set to present'})")
        self.s = Session(self.cfg, self.bm, DRY if self.dry else FULL, True, None if self.dry else self.driver, {}, None,
                         estop=self.estop, input_fn=lambda *_: "", out=log, hw_limits=hw)
        self.twin, self.kin, self.lim = self.s.twin, self.s.twin.kin, self.s.base_lim
        self.lim.plane, self.lim.floor_extra = self.twin.plane_slope(), self.twin.floor_extra()
        self.HOME_Q = _arm.HOME_Q
        g = self.cfg.sag_gain_rad_per_nm
        self.comp = ((lambda q: self.twin.sag.compensate(q, self.lim.lo, self.lim.hi, self.cfg.sag_mode))
                     if self.cfg.sag_compensation and len(g) == 5 and any(g) else None)
        scale = 0.5
        js = np.asarray(self.lim.joint_speed, float) if self.lim.joint_speed is not None else np.full(5, self.lim.max_speed)
        js = np.where(js > 0, js, self.lim.max_speed)
        self.jcap = np.minimum(js, self.lim.max_speed) * scale / HZ             # rad per tick
        self.track_tol, self.track_time = math.radians(self.cfg.track_tol_deg), self.cfg.track_time_s
        self._board()
        self._jaw()
        self._distal_setup()
        self._cams()
        log(f"teleop: ready in {time.time() - t0:.1f} s; board top {1000 * self.top:.1f} mm, floor for the gripper point "
            f"{1000 * (self.floor - self.top):.1f} mm above it; sag comp {'on' if self.comp else 'off'}")

    def _board(self):
        """Square centres, corners and the board top in the scene frame, from the twin's scene (the same model the runner plans on)."""
        import mujoco
        m, d = self.twin.w.m, mujoco.MjData(self.twin.w.m)
        d.qpos[:] = self.twin.w.d.qpos
        mujoco.mj_forward(m, d)
        self.sq, tops = {}, []
        for gi in range(m.ngeom):
            nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, gi) or ""
            if nm.startswith("sq_") and len(nm) == 5:
                c, s, R = d.geom_xpos[gi].copy(), m.geom_size[gi].copy(), d.geom_xmat[gi].reshape(3, 3).copy()
                corners = [c + R @ np.array([sx * s[0], sy * s[1], s[2]]) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
                self.sq[nm[3:]] = (c, corners)
                tops.append(c[2] + s[2])
        if not self.sq:
            raise RuntimeError("no sq_* geoms in the twin's scene: cannot find the board")
        self.top = float(max(tops))
        xy = np.array([v[0][:2] for v in self.sq.values()])
        self.box = (xy.min(0) - 0.07, xy.max(0) + 0.07)                         # the gripper point stays over the board +- 7 cm
        self.center = np.array([xy[:, 0].mean(), xy[:, 1].mean(), self.top])

    def _jaw(self):
        """The fingertips' depth below the tool point (gripper down, jaws open) and the open/close angles."""
        import mujoco
        m, meta = self.twin.w.m, self.twin.w.meta
        rb = meta["robots"][0]
        jaw_b = {rb["gbody"], rb["jbody"]}
        geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] in jaw_b and (m.geom_contype[g] or m.geom_conaffinity[g])]
        self.g_open, self.g_close = 0.30, -0.17
        p = self.center + np.array([0, 0, 0.10])
        q = self._solve_multi(p, self._radial_yaw(p), 0.0)[0]
        d = mujoco.MjData(m)
        d.qpos[:] = self.twin.w.d.qpos
        for a_, v in zip(rb["qadr"][:5], q):
            d.qpos[a_] = v
        d.qpos[rb["qadr"][5]] = self.g_open
        mujoco.mj_kinematics(m, d)
        low = 1e9
        for g in geoms:
            c, h = m.geom_aabb[g][:3], m.geom_aabb[g][3:]
            cs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * h + c
            low = min(low, float((d.geom_xpos[g] + cs @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min()))
        tip = max(0.0, float(d.site_xpos[rb["site"]][2]) - low) if low < 1e8 else 0.012
        self.tip_below = tip
        self.floor = self.top + tip + 0.002

    def _cams(self):
        """The fixed cameras' models (robot frame, mm): screen directions on the board and the squares' outlines in their images."""
        from board_geometry import Camera
        self.cam_models = {}
        p = Path(self.cfg.extrinsics_overhead)
        if p.exists():
            d = json.loads(p.read_text())
            for c in (d if isinstance(d, list) else [d]):
                self.cam_models[c.get("name") or "overhead"] = Camera.from_dict(c)
        self.cam_info = {}
        for name, cm in self.cam_models.items():
            try:
                c = self.center
                pts = np.array([c, c + [0.03, 0, 0], c + [0, 0.03, 0]])
                uv = self._project(cm, pts)
                M = np.c_[uv[1] - uv[0], uv[2] - uv[0]]                        # pixels per (x, y) metre step
                right = np.linalg.solve(M, [1.0, 0.0])
                up = np.linalg.solve(M, [0.0, -1.0])
                squares = {}
                for sqn, (cc, corners) in self.sq.items():
                    squares[sqn] = np.round(self._project(cm, np.array(corners))).astype(int).tolist()
                size = [int(round(2 * cm.K[0, 2])), int(round(2 * cm.K[1, 2]))]
                self.cam_info[name] = dict(right=(right / np.linalg.norm(right)).round(4).tolist(),
                                           up=(up / np.linalg.norm(up)).round(4).tolist(), squares=squares, size=size)
            except Exception as e:            # noqa: BLE001  (a camera without a usable model just gets no overlay)
                log(f"teleop: no overlay for the {name} camera ({type(e).__name__}: {e})")

    def _project(self, cm, pts_scene):
        real = np.array([self.twin.from_scene(np.asarray(p, float)) for p in np.atleast_2d(pts_scene)])
        return cm.project(1000.0 * real)

    # ---------------------------------------------------------------- kinematics
    def _radial_yaw(self, p):
        r = np.asarray(p[:2], float) - np.asarray(self.kin.pan_xy, float)
        return float(math.atan2(-r[0], r[1])) if np.linalg.norm(r) > 1e-6 else 0.0   # jaws across the radial line

    SEEDS = [np.array([0.0, lf, el, wr, 0.0]) for lf in (-0.6, -0.2, 0.2, 0.6) for el in (0.4, 0.9, 1.4) for wr in (0.6, 1.2)]

    def _solve_multi(self, p, yaw, tilt, extra=()):
        best = None
        for s in list(extra) + self.SEEDS:
            r = self.kin.solve(p, yaw, tilt, np.asarray(s, float), iters=60)
            if best is None or r[1] * 1000 + r[2] + 20 * abs(r[3]) < best[1] * 1000 + best[2] + 20 * abs(best[3]):
                best = r
        return best

    def _send_of(self, q5, g):
        q6 = np.append(np.asarray(q5, float) + self.corr, g)
        return q6 if self.comp is None else self.comp(q6)

    def _distal_setup(self):
        """The hand (everything from the wrist-roll body down: jaws, gripper, wrist housing, camera) as hull points for a fast lowest-point test.
        A leaning gripper swings the wrist housing below the jaw tips (at 50 deg of lean and grasp height it reaches 26-38 mm under the board top),
        so the tool-point floor alone does not keep the hand off the board."""
        import mujoco
        cl = self.twin.mo.cl
        pm = cl.pm
        self._dpm, self._dpd = pm, mujoco.MjData(pm)
        self._dpd.qpos[:] = self.twin.w.d.qpos
        self._dqadr = list(cl.rb["qadr"])
        try:
            from scipy.spatial import ConvexHull
        except Exception:                      # noqa: BLE001
            ConvexHull = None
        pts = []
        for gi in cl.distal_g:
            if pm.geom_type[gi] == mujoco.mjtGeom.mjGEOM_MESH:
                mid = pm.geom_dataid[gi]
                V = np.array(pm.mesh_vert[pm.mesh_vertadr[mid]: pm.mesh_vertadr[mid] + pm.mesh_vertnum[mid]], float)
                if ConvexHull is not None and len(V) > 16:
                    try:
                        V = V[ConvexHull(V).vertices]
                    except Exception:          # noqa: BLE001
                        pass
            else:
                a = pm.geom_aabb[gi]
                V = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float) * a[3:] + a[:3]
            pts.append((int(gi), V))
        self._dpts = pts
        log(f"teleop: hand model: {len(pts)} parts, {sum(len(v) for _, v in pts)} hull points")

    def _lowest(self, q5, g=None):
        """Lowest point (m, scene z) of the hand at arm angles q5 and jaw angle g."""
        import mujoco
        d = self._dpd
        for a, v in zip(self._dqadr[:5], np.asarray(q5, float)[:5]):
            d.qpos[a] = v
        if g is not None and len(self._dqadr) > 5:
            d.qpos[self._dqadr[5]] = g
        mujoco.mj_kinematics(self._dpm, d)
        z = np.inf
        for gi, V in self._dpts:
            z = min(z, float(d.geom_xpos[gi][2] + (V @ d.geom_xmat[gi][6:9]).min()))
        return z

    def _pose_ok(self, q5, g, ref=None):
        """The runner's command check, the tool-point floor, and the whole hand above the board top
        (or, when it starts lower than that, never lower than ref: the target's or the last command's lowest point)."""
        from real.safety import command_ok
        if not command_ok(self._send_of(q5, g), self.lim, self.twin.tcp_of):
            return False
        if float(self.kin.fk(q5)[0][2]) < self.floor - 1e-4:
            return False
        low = self._last_low = self._lowest(q5, g)
        ref = self._low_goal if ref is None else ref
        return low >= self.top + BODY_CLEAR or low >= ref - 1e-4

    def _accept(self, p, yaw, tilt):
        p = np.asarray(p, float).copy()
        lo = np.array([self.box[0][0], self.box[0][1], self.floor])
        hi = np.array([self.box[1][0], self.box[1][1], self.top + 0.26])
        cur = self.target_p
        for k in range(3):        # outside the box a step may only lead back in: no jump when the arm starts outside it
            if (p[k] < lo[k] and p[k] < cur[k]) or (p[k] > hi[k] and p[k] > cur[k]):
                p[k] = cur[k]
        q, perr, terr, yerr = self.kin.solve(p, yaw, tilt, self.q_goal[:5], iters=10)
        if perr > POS_TOL or terr > TILT_TOL or abs(yerr) > YAW_TOL or not self._pose_ok(q, self.g_cmd):
            return False
        self.target_p, self.target_yaw, self.target_tilt, self.q_goal = p, yaw, tilt, q
        self._low_goal = self._last_low
        return True

    def _accept_auto(self, p, yaw, tilt, auto, level):
        """_accept; if the tilt asked for cannot reach p, the nearest tilt within this tick's lean budget that can.
        With level, the tilt first eases toward the preferred one (while the user drives across the board)."""
        if not auto:
            return self._accept(p, yaw, tilt)
        cands = []
        if level:
            lv = LEVEL_DPS / HZ
            cands.append(tilt + float(np.clip(self.pref_tilt - tilt, -lv, lv)))
        cands.append(tilt)
        step = AUTO_TILT_DPS / HZ
        for k in (0.5, 1.0):
            cands += sorted((tilt + k * step, tilt - k * step), key=lambda v: abs(v - self.pref_tilt))
        seen = set()
        for tt in cands:
            key = round(tt, 4)
            if key in seen or abs(tt) > TILT_LIM:
                continue
            seen.add(key)
            if self._accept(p, yaw, tt):
                return True
        return False

    def _adopt_measured(self):
        """Target := where the arm is now (after a freeze, an autopilot leg, at start)."""
        q = self.driver.read_q()
        self.q_meas = q
        self.q_cmd = q[:5].copy()
        self.q_goal = q[:5].copy()
        self.g_cmd = float(q[5])
        p, _, _ = self.kin.tilt_yaw(q[:5])
        tilt, yaw = self.kin.tilt_yaw_deg(q[:5])
        self.target_p, self.target_yaw, self.target_tilt = p.copy(), yaw, tilt
        self.workable = abs(tilt) <= TILT_LIM + 10 and self.box[0][0] - 0.12 <= p[0] <= self.box[1][0] + 0.12 \
            and self.box[0][1] - 0.12 <= p[1] <= self.box[1][1] + 0.12 and p[2] >= self.floor - 0.005
        self.gm_prev, self.synced = float(q[5]), False
        self.contact_n, self.contact = 0, False
        self.bad_since = None
        self.corr = np.zeros(5)                   # the sag model's residual, learnt while the arm stands still (as the runner's hold correction)
        if not self.dry:
            self._take_over_goals(q)
        self._low_goal = self._low_cmd = self._lowest(q[:5], float(q[5]))

    def _take_over_goals(self, q):
        """Start from what the servos already hold: the correction is set so the first command reproduces their goals (no jump,
        no sag), and the jaws keep their goal (a held piece stays squeezed)."""
        try:
            g = self.driver.robot.bus.sync_read("Goal_Position")
            goal = np.asarray(self.driver.units.from_lerobot({f"{m}.pos": v for m, v in g.items()}), float)
        except Exception as e:                 # noqa: BLE001
            log(f"teleop: could not read the servos' goals ({e}); starting from the present pose")
            return
        corr = np.zeros(5)
        for _ in range(3):
            q6 = np.append(self.q_cmd + corr, goal[5])
            out = q6 if self.comp is None else self.comp(q6)
            corr = np.clip(corr + (goal[:5] - out[:5]), -CORR_MAX, CORR_MAX)
        self.corr = corr
        self.g_cmd = float(goal[5])
        if self.g_cmd < float(q[5]) - math.radians(2.0):
            self.contact, self.contact_n = True, 0        # the jaws are squeezing something: keep it
        log(f"teleop: took over the servos' goals (correction {np.degrees(corr).round(2).tolist()} deg, jaw goal {math.degrees(self.g_cmd):.1f} deg)")

    # ---------------------------------------------------------------- threads
    def reader(self):
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                m = json.loads(line)
            except ValueError:
                continue
            t = m.get("t")
            if t == "in":
                with self.mu:
                    self.inp, self.inp_t = m, time.monotonic()
            elif t == "estop":
                self.trip("E-STOP pressed")
            elif t == "ping":
                send({"t": "pong", "ts": m.get("ts")})
            elif t == "view":
                if m.get("main") in CAMS:
                    self.main_cam = m["main"]
            elif t == "quality":
                self.quality = int(m.get("q", 1))
            elif t == "night":
                self.night_req = bool(m.get("on"))
            else:
                self.cmds.put(m)
        self.cmds.put({"t": "lost", "why": "the bridge closed the input"})

    def trip(self, why):
        self.estopped = True
        self.estop.trip()
        self.frozen_why = why

    def cam_loop(self):
        import cv2
        last = {n: 0.0 for n in CAMS}
        sent = {n: 0.0 for n in CAMS}
        while not self.stop.is_set():
            if self.night_req != self.night_on:
                self._set_night(self.night_req)
            now = time.monotonic()
            for i, name in enumerate(CAMS):
                cam = self.rig.get(name)
                if cam is None:
                    continue
                main = name == self.main_cam
                fps = (12.0 if main else 4.0) * (0.5 if self.quality == 0 else 1.0)
                if now - last[name] < 1.0 / fps:
                    continue
                last[name] = now
                night = self.night_on and name in NIGHT
                try:
                    f = cam.latest(raw=True, max_age=2.5 if night else 1.0)
                    t_cap = cam._t
                except Exception:       # noqa: BLE001  (a stale camera: the browser shows the frame age)
                    continue
                if t_cap == sent[name]:  # no new picture yet (the night view gives about one a second)
                    continue
                sent[name] = t_cap
                w = (800 if self.quality >= 2 else 640) if main else 384
                h = int(round(w * f.shape[0] / f.shape[1]))
                small = cv2.resize(f, (w, h), interpolation=cv2.INTER_AREA)
                self.light[name] = round(float(small[::8, ::8].mean()), 1)
                if night:
                    small = self._night_picture(name, small)
                bgr = cv2.cvtColor(small, cv2.COLOR_RGB2BGR)
                qual = 72 if main else 60
                ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, qual])
                while ok and len(jpg) > 60000 and qual > 30:
                    qual -= 12
                    ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, qual])
                if ok:
                    emit(b"J", struct.pack(">BdHHHH", i, t_cap, w, h, f.shape[1], f.shape[0]) + jpg.tobytes())
            time.sleep(0.01)

    def _night_picture(self, name, small):
        fl = small.astype(np.float32)
        acc, n = self._night_acc.get(name, (None, 0))
        if acc is not None and acc.shape != fl.shape:            # the view changed size (main view switched)
            acc, n = None, 0
        if name == "wrist":      # averaged while the arm holds still: one 1 s picture is grainy, a few are clean
            qc, q0 = self.q_cmd.copy(), self._night_q.get(name)
            if acc is not None and q0 is not None and float(np.abs(qc - q0).max()) < math.radians(0.3):
                fl = 0.6 * acc + 0.4 * fl
            self._night_acc[name], self._night_q[name] = (fl, 1), qc
            return night_look(fl)
        # the overhead: the board stands still while the arm moves, so a running mean with no reset (the moving arm smears)
        n = min(n + 1, NIGHT_STACK)
        fl = fl if acc is None else acc + (fl - acc) / n
        self._night_acc[name] = (fl, n)
        return night_gray(fl)

    def _set_night(self, on):
        """The night view on or off for the cameras in NIGHT (in the camera thread). Off puts each camera's own settings back."""
        import cv2
        self.night_on = on
        try:
            if on:
                props = (("auto", cv2.CAP_PROP_AUTO_EXPOSURE), ("exp", cv2.CAP_PROP_EXPOSURE), ("gain", cv2.CAP_PROP_GAIN))
                cams = {n: self.rig[n] for n in NIGHT if n in self.rig}
                saved = json.loads(NIGHT_SAVED.read_text()) if NIGHT_SAVED.exists() else {}
                for n, cam in cams.items():
                    saved.setdefault(n, {k: cam.cap.get(p) for k, p in props})
                NIGHT_SAVED.write_text(json.dumps(saved))
                self._night_acc.clear()
                for n, cam in cams.items():
                    for k, p in props:
                        cam.cap.set(p, NIGHT[n][k])
                log(f"teleop: night view on: {', '.join(sorted(cams))} at their longest exposure, full gain")
            else:
                self._restore_night()
        except Exception as e:                   # noqa: BLE001  (a camera control failing must not stop the video)
            log(f"teleop: night view: {e}")

    def _restore_night(self):
        """The saved cameras back on their own settings. A camera that is not open stays in the file for a later run."""
        import cv2
        if not NIGHT_SAVED.exists():
            return
        saved = json.loads(NIGHT_SAVED.read_text())
        if "auto" in saved:                      # an older run's file: the wrist camera only
            saved = {"wrist": saved}
        for n, s in list(saved.items()):
            cam = self.rig.get(n)
            if cam is None:
                continue
            cam.cap.set(cv2.CAP_PROP_GAIN, s["gain"])
            cam.cap.set(cv2.CAP_PROP_EXPOSURE, s["exp"])
            cam.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, s["auto"])
            del saved[n]
            log(f"teleop: {n} camera back on its own settings {s}")
        if saved:
            NIGHT_SAVED.write_text(json.dumps(saved))
        else:
            NIGHT_SAVED.unlink()

    # ---------------------------------------------------------------- control
    def hold_here(self, why, release=False):
        """Freeze (never cut torque) and the target follows the arm. The servos stay on the last command, which is at most a tick
        ahead of the arm: no sag. When the arm lags it (blocked, pushing) or release is asked: goal := present, which stops the
        push at the cost of one gravity sag step."""
        if not self.dry:
            try:
                q = self.driver.read_q()
                if release or np.abs(self.q_cmd - q[:5]).max() > HOLD_RELEASE:
                    self.driver.hold()
                else:
                    self.driver.send_q(self._send_of(self.q_cmd, self.g_cmd))
            except Exception as e:           # noqa: BLE001
                log(f"teleop: hold failed ({e})")
                try:
                    self.driver.hold()
                except Exception:            # noqa: BLE001
                    pass
        self.frozen_why = why
        self._adopt_measured()

    def tick(self):
        now = time.monotonic()
        q = self.driver.read_q()
        self.q_meas = q
        if self.estopped or self.frozen_why:
            return
        with self.mu:
            inp, age = dict(self.inp), now - self.inp_t
        closed_now = self.g_cmd < self.g_open - 0.05
        if inp.get("sync"):
            self.synced = True
        if not self.synced:
            inp["grip"] = closed_now          # the browser has not yet taken the jaws' state over: keep it
        if age > DEADMAN_S:
            inp = {"grip": inp.get("grip", closed_now)}
        if not self.workable:
            inp = {"grip": inp.get("grip", closed_now)}
        sp = SLOW if inp.get("slow") else FAST
        dt = 1.0 / HZ
        mv = np.clip(np.asarray(inp.get("mv", [0, 0, 0]), float)[:3], -1, 1)
        if np.linalg.norm(mv[:2]) > 1:
            mv[:2] /= np.linalg.norm(mv[:2])
        dp = mv * sp["v"] * dt
        dyaw = float(np.clip(inp.get("yaw", 0.0), -1, 1)) * sp["yaw"] * dt
        dtilt = float(np.clip(inp.get("tilt", 0.0), -1, 1)) * sp["tilt"] * dt
        self.reach_ok = True
        if dp.any() or dyaw or dtilt:
            tilt_new = float(np.clip(self.target_tilt + dtilt, -TILT_LIM, TILT_LIM))
            auto = not dtilt                      # the user's own tilt wins; otherwise the tilt leans by itself to keep reaching
            level = auto and bool(dp[:2].any())   # and eases back toward the preferred tilt while driving across the board
            if not self._accept_auto(self.target_p + dp, self.target_yaw + dyaw, tilt_new, auto, level):
                ok_any = False                 # slide along the limit: take each part that is still reachable on its own
                for part in ("xy", "z", "yaw", "tilt"):
                    p, y, t = self.target_p.copy(), self.target_yaw, self.target_tilt
                    if part == "xy" and dp[:2].any():
                        p[:2] += dp[:2]
                    elif part == "z" and dp[2]:
                        p[2] += dp[2]
                    elif part == "yaw" and dyaw:
                        y += dyaw
                    elif part == "tilt" and dtilt:
                        t = tilt_new
                    else:
                        continue
                    ok_any |= self._accept_auto(p, y, t, auto and part in ("xy", "z"), level and part == "xy")
                self.reach_ok = ok_any
            if dtilt and abs(self.target_tilt - tilt_new) < 1e-6:
                self.pref_tilt = self.target_tilt
        # the joints step toward the goal at the capped rate
        self.q_cmd = self.q_cmd + np.clip(self.q_goal - self.q_cmd, -self.jcap, self.jcap)
        # the jaws: close until they meet something (then squeeze a little and hold), or open
        want_closed = bool(inp.get("grip", False))
        gm = float(q[5])
        moving = abs(gm - self.gm_prev) > math.radians(0.4)
        self.gm_prev = gm
        if want_closed:
            if not self.contact:
                self.g_cmd = max(self.g_close, self.g_cmd - GRIP_RATE * dt)
                if not self.dry and gm - self.g_cmd > CONTACT_RAD and not moving and gm > self.g_close + math.radians(3):
                    self.contact_n += 1
                    if self.contact_n >= 3:
                        self.contact = True
                        self.g_cmd = gm - math.radians(self.cfg.grip_squeeze_deg)
                else:
                    self.contact_n = 0
        else:
            self.contact, self.contact_n = False, 0
            self.g_cmd = min(self.g_open, self.g_cmd + GRIP_RATE * dt)
        if not self.dry and np.abs(self.q_goal - self.q_cmd).max() < 1e-4:     # standing: learn what the sag model misses
            self.corr = np.clip(self.corr + CORR_GAIN * (self.q_cmd - q[:5]), -CORR_MAX, CORR_MAX)
        if not self._pose_ok(self.q_cmd, self.g_cmd, ref=min(self._low_goal, self._low_cmd)):
            self.reach_ok = False
            return                                # never send a pose outside the limits: the servos keep the last good goal
        self._low_cmd = self._last_low
        if self.dry:
            self.q_sim = np.append(self.q_cmd, self.g_cmd)
            return
        self.driver.send_q(self._send_of(self.q_cmd, self.g_cmd))
        err = np.abs(self.q_cmd - q[:5])
        if err.max() > self.track_tol:
            if self.bad_since is None:
                self.bad_since = now
            elif now - self.bad_since > self.track_time:
                j = ["pan", "shoulder", "elbow", "wrist flex", "wrist roll"][int(err.argmax())]
                self.hold_here(release=True, why=f"Blocked: the {j} could not follow ({math.degrees(err.max()):.0f} deg behind). Back off, then R to resume.")
        else:
            self.bad_since = None

    def autopilot_ready(self):
        """Straight up to a safe height, then the runner's own checked path to the ready pose."""
        if self.dry:
            log("teleop (dry): the ready move is skipped")
            return
        self.state = "auto"
        self.why = "Going up, then to the ready pose ..."
        self.status()
        safe = self.top + SAFE_UP
        t_end = time.monotonic() + 8.0
        while self.target_p[2] < safe - 1e-3 and time.monotonic() < t_end and not self.estopped:
            p = self.target_p.copy()
            p[2] = min(safe, p[2] + FAST["v"] / HZ)
            if not self._accept(p, self.target_yaw, self.target_tilt):
                break
            self.q_cmd = self.q_cmd + np.clip(self.q_goal - self.q_cmd, -self.jcap, self.jcap)
            if self._pose_ok(self.q_cmd, self.g_cmd, ref=min(self._low_goal, self._low_cmd)):
                self._low_cmd = self._last_low
                self.driver.send_q(self._send_of(self.q_cmd, self.g_cmd))
            self.q_meas = self.driver.read_q()
            time.sleep(1.0 / HZ)
        if self.estopped:
            return
        try:
            self.s.go_ready()
            log("teleop: at the ready pose")
        except Exception as e:                # noqa: BLE001  (a refused plan or an abort: hold where it is)
            log(f"teleop: the ready move stopped: {type(e).__name__}: {e}")
            self.hold_here(f"The ready move stopped: {e}", release=True)     # q_cmd is stale after the runner's own moves
            return
        self._adopt_measured()
        self.frozen_why = None

    def status(self, extra=None):
        q = self.q_meas
        p = self.kin.fk(q[:5])[0]
        tilt, yaw = self.kin.tilt_yaw_deg(q[:5])
        st = {"t": "st", "mode": "dry" if self.dry else "live", "state": self.state, "why": self.why,
              "estop": self.estopped, "frozen": self.frozen_why, "reach": bool(getattr(self, "reach_ok", True)),
              "workable": bool(self.workable), "q": np.degrees(q).round(1).tolist(),
              "qc": np.degrees(np.append(self.q_cmd, self.g_cmd)).round(1).tolist(),
              "tcp": (1000 * p).round(1).tolist(), "target": (1000 * self.target_p).round(1).tolist(),
              "h": round(1000 * (p[2] - self.top), 1), "tip": round(1000 * (self._lowest(q[:5], float(q[5])) - self.top), 1),
              "yaw": round(math.degrees(yaw), 1), "tilt": round(tilt, 1), "ttilt": round(self.target_tilt, 1),
              "grip": {"cmd": round(math.degrees(self.g_cmd), 1), "meas": round(math.degrees(float(q[5])), 1),
                       "closed": self.g_cmd < self.g_open - 0.05, "contact": bool(self.contact)},
              "loop_ms": round(self.loop_ms, 1), "load": self.load, "temp": self.temp, "main": self.main_cam,
              "rad": self._radial(p), "light": self.light, "night": self.night_on, "pref": round(self.pref_tilt, 1), "corr": np.degrees(self.corr).round(2).tolist()}
        px = {}
        for name, cm in self.cam_models.items():
            try:
                pts = np.array([p, [p[0], p[1], self.top], self.target_p])
                px[name] = np.round(self._project(cm, pts)).astype(int).tolist()
            except Exception:                  # noqa: BLE001
                pass
        st["px"] = px
        if extra:
            st.update(extra)
        send(st)

    def _radial(self, p):
        r = np.asarray(p[:2], float) - np.asarray(self.kin.pan_xy, float)
        n = float(np.linalg.norm(r))
        return (r / n).round(3).tolist() if n > 1e-6 else [0.0, 1.0]

    def hello(self):
        send({"t": "hello", "mode": "dry" if self.dry else "live", "cams": self.cam_info, "names": list(CAMS),
              "open": [n for n in CAMS if n in self.rig], "board_top_mm": round(1000 * self.top, 1),
              "floor_mm": round(1000 * (self.floor - self.top), 1), "robot_color": self.cfg.robot_color,
              "pan_xy": np.asarray(self.kin.pan_xy, float).round(4).tolist(), "hz": HZ,
              "speeds": {"fast_mm_s": 1000 * FAST["v"], "slow_mm_s": 1000 * SLOW["v"]}, "board": self._board_map(),
              "pieces_mm": self._piece_heights(), "night_cams": [n for n in CAMS if n in NIGHT and n in self.rig]})

    def _piece_heights(self):
        out = {}
        for k in ("pawn", "knight", "bishop", "rook", "queen", "king"):
            try:
                out[k] = round(1000 * float(self.twin.L.piece_height(k)), 1)
            except Exception:                  # noqa: BLE001
                pass
        return out

    def _board_map(self):
        """The board seen from above (mm, the planner's frame) for the page's map: square outlines, the arm's base, 'away from the robot'."""
        pan = np.asarray(self.kin.pan_xy, float)
        up = self.center[:2] - pan
        up = up / max(float(np.linalg.norm(up)), 1e-9)
        return {"sq": {n: [[round(1000 * c[0], 1), round(1000 * c[1], 1)] for c in corners] for n, (cc, corners) in self.sq.items()},
                "pan": (1000 * pan).round(1).tolist(), "up": up.round(4).tolist()}

    def run(self):
        self.build()
        from real.cameras import open_rig
        from real.camlock import cameras_for_run
        cams_ctx = cameras_for_run(out=log)
        cams_ctx.__enter__()
        try:
            self.rig = {} if self.a.no_cameras else open_rig(self.cfg, undistort=False)
        except Exception as e:                   # noqa: BLE001  (teleop without video is pointless but the arm must still be safe)
            log(f"teleop: cameras failed to open: {e}")
            self.rig = {}
        log(f"teleop: cameras {sorted(self.rig)}")
        if NIGHT_SAVED.exists():
            log("teleop: an earlier run ended in the night view")
            self._restore_night()
        self._adopt_measured()
        self.q_sim = np.append(self.q_cmd, self.g_cmd)
        self.state = "ok" if self.workable else "needs_ready"
        self.why = "" if self.workable else "The arm is not in a working pose: press H (B on a controller) to go to the ready pose."
        self.hello()
        threading.Thread(target=self.reader, daemon=True).start()
        cam_th = threading.Thread(target=self.cam_loop, daemon=True)
        cam_th.start()
        n, next_t, last_load = 0, time.monotonic(), 0.0
        try:
            while True:
                try:
                    c = self.cmds.get_nowait()
                except queue.Empty:
                    c = None
                if c is not None:
                    t = c.get("t")
                    if t == "resume":
                        if self.estopped or self.frozen_why:
                            self.estop.reset()
                            self.estopped, self.frozen_why = False, None
                            self._adopt_measured()
                            log("teleop: resumed")
                    elif t == "ready" and not self.estopped:
                        self.frozen_why = None
                        self.autopilot_ready()
                        self.state = "ok" if self.workable else "needs_ready"
                        self.why = ""
                    elif t in ("bye", "lost"):
                        log(f"teleop: {t}: {c.get('why', '')}: holding here and ending")
                        break
                    elif t == "hello":
                        self.hello()
                t0 = time.monotonic()
                if self.estopped and self.state != "estop":
                    self.hold_here(self.frozen_why or "E-STOP")
                    self.state, self.why = "estop", "E-STOP: the arm is frozen. R resumes."
                elif self.frozen_why and not self.estopped:
                    self.state, self.why = "frozen", self.frozen_why
                elif not self.estopped and not self.frozen_why and self.state in ("estop", "frozen"):
                    self.state, self.why = ("ok", "") if self.workable else ("needs_ready", "Press H (B) to go to the ready pose.")
                elif self.state == "needs_ready" and self.workable:
                    self.state, self.why = "ok", ""
                self.tick()
                if not self.dry and time.monotonic() - last_load > 0.25:
                    last_load = time.monotonic()
                    try:
                        tel = self.driver.read_telemetry()
                        self.load = tel.get("load")
                        if "temp" in tel:
                            self.temp = tel["temp"]
                    except Exception:            # noqa: BLE001
                        pass
                self.loop_ms = 0.9 * self.loop_ms + 0.1 * (1000 * (time.monotonic() - t0))
                n += 1
                if n % 2 == 0:
                    self.status()
                next_t += 1.0 / HZ
                time.sleep(max(0.0, next_t - time.monotonic()))
                if time.monotonic() - next_t > 0.5:
                    next_t = time.monotonic()
        finally:
            self.stop.set()
            # no goal := present here: the servos keep the last command (hold_here already stopped any motion)
            cam_th.join(timeout=3.0)
            if NIGHT_SAVED.exists():
                try:
                    self._restore_night()
                    time.sleep(1.2)              # the last 1 s exposure ends before the camera closes (close() waits only 1 s for its reader)
                except Exception as e:           # noqa: BLE001
                    log(f"teleop: could not restore the night cameras: {e}")
            for cam in self.rig.values():
                try:
                    cam.close()
                except Exception:                # noqa: BLE001
                    pass
            cams_ctx.__exit__(None, None, None)
            self.driver.close()                  # torque stays ON: the arm holds where it is
            log("teleop: closed (torque stays on)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="calib/ik_real_long.json")
    ap.add_argument("--dry", action="store_true", help="never command a servo")
    ap.add_argument("--no-cameras", action="store_true")
    a = ap.parse_args()
    fd, lp = take_arm_lock()
    if fd is None:
        why = arm_busy_why(lp)
        log(f"teleop: {why} (lock {lp})")
        send({"t": "fatal", "why": why})
        sys.exit(3)
    tele = Teleop(a)

    def on_sig(signum, frame):
        tele.trip("E-STOP (Ctrl-C / stop from chessbot)")
        tele.cmds.put({"t": "bye", "why": f"signal {signum}"})
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)
    signal.signal(signal.SIGHUP, on_sig)
    try:
        tele.run()
    except Exception as e:                       # noqa: BLE001
        import traceback
        traceback.print_exc()
        send({"t": "fatal", "why": f"{type(e).__name__}: {e}"})
        try:
            tele.driver.hold()
        except Exception:                        # noqa: BLE001
            pass
        sys.exit(1)


if __name__ == "__main__":
    main()
