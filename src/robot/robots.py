"""Two robots with one interface, so the same move loop runs in the simulator and on the real arm.

observe() -> ({"overhead": HxWx3 RGB uint8, "wrist": ...}, state6)   images already undistorted
state()   -> state6                                                    cheap read, no cameras
act(a6)                                                                one target, held until the next
tick(t_next)                                                           sim: step physics; real: wait
go_ready() / go_rest()                                                 slow moves between moves

state6 and a6 are Kripner's units, the ones the checkpoint uses: 5 arm joints in his calibrated
degrees, then the gripper in degrees (mapping.grip_0_100_to_deg of his 0..100).
"""

import json
import os
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
VLA = Path(os.environ.get("VLA_CHESS", ROOT / "third_party" / "vla-chess"))
CALIB_DIR = ROOT / "calib"


def ready_wire():
    """READY (where every move starts and ends) in Kripner's wire units: 5 arm degrees + gripper 0..100."""
    import model as M
    from arm import mapping as J

    return np.array(J.wire_from_ticks(M.READY_TICKS))


def rest_wire():
    """The folded rest pose: safe to switch the torque off there."""
    import model as M
    from arm import mapping as J

    return np.array(J.wire_from_ticks(M.HOME_TICKS))


def state_from_wire(w):
    from arm import mapping as J

    w = np.asarray(w, float)
    return np.concatenate([w[:5], [float(J.grip_0_100_to_deg(w[5]))]])


def wire_from_state(s):
    from arm import mapping as J

    s = np.asarray(s, float)
    return np.concatenate([s[:5], [float(J.grip_deg_to_0_100(s[5]))]])


def board_pose_file(path, dx_mm=0.0, dy_mm=0.0, yaw_deg=0.0):
    """A board pose JSON (the format Kripner's scene and planner read), moved from the nominal pose."""
    from chess import task as T

    x, y = T.BOARD_CENTER[0] + dx_mm / 1000, T.BOARD_CENTER[1] + dy_mm / 1000
    r = np.radians(yaw_deg)
    m = np.eye(4)
    m[:2, :2] = [[np.cos(r), -np.sin(r)], [np.sin(r), np.cos(r)]]
    m[:3, 3] = [x, y, T.BOARD_TOP]
    save_json(path, {"T_base_board": m.tolist(), "center_m": [x, y, T.BOARD_TOP], "yaw_deg": yaw_deg,
                     "tilt_deg": 0.0})
    return path


class SimRobot:
    """Kripner's MuJoCo twin: his arm (fitted servo dynamics), board, king and the two cameras."""

    realtime = False

    def __init__(self, control_hz=15.0, cam_w=640, cam_h=360, king="e2", board_pose=None):
        os.environ.setdefault("MUJOCO_GL", "egl")
        import mujoco
        from chess.sim import scene

        self.mj, self.scene = mujoco, scene
        kw = {"board_pose": Path(board_pose)} if board_pose else {}
        self.model, self.meta = scene.build(cam_w=cam_w, cam_h=cam_h, **kw)
        self.data = mujoco.MjData(self.model)
        self.model.vis.global_.offwidth = max(int(self.model.vis.global_.offwidth), cam_w)
        self.model.vis.global_.offheight = max(int(self.model.vis.global_.offheight), cam_h)
        self.renderer = mujoco.Renderer(self.model, height=cam_h, width=cam_w)
        self.substeps = max(1, int(round((1.0 / control_hz) / self.model.opt.timestep)))
        self.arm_q, self.arm_c = list(self.meta["arm_qposadr"]), list(self.meta["arm_ctrladr"])
        self.king_q = self.meta["king_qposadr"]
        self.data.qpos[:] = self.meta["qpos_ready"]
        self.place_king(king)
        self.go_ready()

    def place_king(self, square, dx_mm=0.0, dy_mm=0.0):
        from chess import task as T

        x, y = self.scene.cell_world(T.cell_from_name(square), self.meta["board_pose"], dx_mm / 1000, dy_mm / 1000)
        self.data.qpos[self.king_q:self.king_q + 7] = [x, y, T.BOARD_TOP + 0.001, 1, 0, 0, 0]
        self.data.qvel[:] = 0.0
        self.mj.mj_forward(self.model, self.data)

    def king_square(self):
        """The square under the king's centre (ground truth, for checking a move)."""
        from chess import task as T

        xy = np.asarray(self.data.qpos[self.king_q:self.king_q + 2])
        cells = [(r, c) for r in range(8) for c in range(8)]
        d = [np.linalg.norm(np.asarray(self.scene.cell_world(cell, self.meta["board_pose"])) - xy) for cell in cells]
        return T.cell_name(cells[int(np.argmin(d))])

    def king_toppled(self):
        from chess.sim import truth

        return truth.up_cos(self.data.qpos[self.king_q + 3:self.king_q + 7]) < truth.TOPPLED_COS

    def _render(self):
        from chess.sim import scene

        out = {}
        for key, cam in (("wrist", scene.WRIST_CAM), ("overhead", scene.OVERHEAD_CAM)):
            self.renderer.update_scene(self.data, camera=cam)
            out[key] = self.renderer.render().copy()
        return out

    def state(self):
        from arm import mapping as J

        return J.deg_from_qpos(np.asarray(self.data.qpos[self.arm_q], float))

    def observe(self):
        return self._render(), self.state()

    def act(self, a6):
        from arm import mapping as J

        q5, jaw = J.urdf_from_deg(np.asarray(a6, float))
        self.data.ctrl[self.arm_c] = np.concatenate([q5, [float(jaw)]])

    def tick(self, t_next=None):
        for _ in range(self.substeps):
            self.mj.mj_step(self.model, self.data)

    def go_ready(self):
        self.data.qpos[self.arm_q] = np.asarray(self.meta["qpos_ready"])[self.arm_q]
        self.data.qvel[:] = 0.0
        self.mj.mj_forward(self.model, self.data)
        self.data.ctrl[self.arm_c] = self.data.qpos[self.arm_q]

    def go_rest(self):
        pass

    def close(self):
        self.renderer.close()   # free the GL context before the interpreter tears OpenGL down


def lerobot_calibration_file(robot_id, kind="robots/so_follower"):
    from lerobot.utils.constants import HF_LEROBOT_CALIBRATION

    return Path(HF_LEROBOT_CALIBRATION) / kind / f"{robot_id}.json"


class RealRobot:
    """Your SO-101 follower through LeRobot 0.6.1, with the overhead and wrist cameras.

    Joints go through JointBridge (your calibration <-> Kripner's), images through Kripner's Undistorter
    with YOUR intrinsics (calib/camera_intrinsics_<camera>.json from calib_charuco.py)."""

    realtime = True

    def __init__(self, port, robot_id="follower", overhead=0, wrist=2, control_hz=15.0, max_step_deg=8.0,
                 calib_dir=CALIB_DIR, dry_run=False):
        from camera.undistort import Undistorter
        from joint_bridge import JointBridge
        from lerobot.cameras.opencv.configuration_opencv import OpenCVCameraConfig
        from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

        def cam(src):
            src = int(src) if str(src).isdigit() else src
            # MJPG: these cameras only do 1280x720 at 30 fps compressed; the intrinsics are for 1280x720
            return OpenCVCameraConfig(index_or_path=src, width=1280, height=720, fps=30, fourcc="MJPG")

        self.dt, self.dry_run = 1.0 / control_hz, dry_run
        self.robot = SO101Follower(SO101FollowerConfig(
            port=port, id=robot_id, use_degrees=True, max_relative_target=max_step_deg,
            cameras={"overhead": cam(overhead), "wrist": cam(wrist)}))
        calib_dir = Path(calib_dir)
        self.undistort = {}
        for c in ("overhead", "wrist"):
            p = calib_dir / f"camera_intrinsics_{c}.json"
            if not p.exists():
                raise FileNotFoundError(f"{p} is missing: calibrate the {c} camera first (README, step 4)")
            self.undistort[c] = Undistorter(c, path=str(p))
        ours = lerobot_calibration_file(robot_id)
        if not ours.exists():
            raise FileNotFoundError(f"{ours} is missing: calibrate the arm with lerobot-calibrate first (README)")
        residual = calib_dir / "joint_residual_deg.json"
        self.bridge = JointBridge.from_files(ours, VLA / "arm" / "so101_follower_calib.json",
                                             residual if residual.exists() else None)

    def connect(self):
        self.robot.connect()  # asks before writing the calibration file to the motors if they differ
        present = self.robot.bus.sync_read("Present_Position")
        self.robot.send_action({f"{m}.pos": v for m, v in present.items()})  # goal = where it is: no jump

    def _wire(self, reading):
        return self.bridge.to_kripner(self.bridge.array_from_lerobot(reading))

    def state(self):
        present = self.robot.bus.sync_read("Present_Position")
        return state_from_wire(self._wire({f"{m}.pos": v for m, v in present.items()}))

    def observe(self):
        obs = self.robot.get_observation()
        images = {c: self.undistort[c](obs[c]) for c in ("overhead", "wrist")}
        return images, state_from_wire(self._wire(obs))

    def send_wire(self, wire):
        if not self.dry_run:
            self.robot.send_action(self.bridge.lerobot_from_array(self.bridge.from_kripner(wire)))

    def act(self, a6):
        self.send_wire(wire_from_state(a6))

    def tick(self, t_next):
        time.sleep(max(0.0, t_next - time.monotonic()))

    def go_to(self, target_wire, seconds=3.0):
        start = wire_from_state(self.state())
        n = max(1, int(seconds / self.dt))
        t = time.monotonic()
        for i in range(1, n + 1):
            self.send_wire(start + (np.asarray(target_wire) - start) * i / n)
            t += self.dt
            self.tick(t)

    def go_ready(self):
        self.go_to(ready_wire())

    def go_rest(self):
        self.go_to(rest_wire(), seconds=4.0)

    def close(self):
        self.robot.disconnect()


def save_json(path, obj):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(json.dumps(obj, indent=1) + "\n")
