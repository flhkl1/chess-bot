"""The runner-facing API (dry runs only: nothing here moves the arm; the runner executes the returned poses through its own safe planner).

    s = ProbeSession(rig, lib, reader, shared_error_floor=f)   # reader = reader_bridge.ReaderBridge() (percep-model's read_views) or ModelledReader() before the model exists
    P = s.read_board({"overhead": img_o, "diagonal": img_d})            # fused (64,13) posterior of the two fixed cameras
    poses = s.plan_probe(P, q_now)                     # [WristPose(q (5, rad), T_robot_cam (4,4, m), squares, eta, seconds)] in visiting order
    P = s.update(wrist_image, poses[0])                # fused posterior including that wrist look  (call plan_probe again)

Fusion has ONE implementation: reader.read_views([(image, camera, weights, pose?)...]) re-fuses everything seen so far (static board).
The weights are this package's geometric prediction in 0..1 per square (in frame, pixel size, expected occlusion by neighbours); w = 0 means no information.
Stop when s.certify()['certified'] (board_conf capped by the REQUIRED shared_error_floor). 'cannot certify' is a result, not a failure: it lists the squares to confirm by other means."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .probe_planner import Library, ObsModel, ProbePlanner, board_conf, certified_conf
from .rig import SQ, Rig
from .visibility import expected_vis_from, sample_boards, view_stats


@dataclass
class WristPose:
    q: np.ndarray
    T_robot_cam: np.ndarray
    squares: list
    eta: float
    seconds: float
    lib_index: int


class ProbeSession:
    def __init__(self, rig: Rig, lib: Library, reader, *, shared_error_floor: float, board_error_floor: float | None = None, target=0.99, prune=dict(per_square=6, max_size=1500), obs: ObsModel | None = None, prefer_profile=False):
        if not (isinstance(shared_error_floor, (int, float)) and 0.0 < shared_error_floor < 1.0):
            raise ValueError("shared_error_floor is REQUIRED and must be in (0, 1): an upper bound, measured on real paired fixed-and-wrist reads, of P(all views of a square are wrong the same way). 0 would certify boards the data cannot support.")
        from .probe_planner import MEASURED_BOARD_ERROR_SINGLE_VIEW
        bef = MEASURED_BOARD_ERROR_SINGLE_VIEW if board_error_floor is None else board_error_floor
        if not (isinstance(bef, (int, float)) and 0.0 < bef < 1.0):
            raise ValueError("board_error_floor must be in (0, 1) (default: the measured single-view board error 0.229); 0 would certify what the data cannot support")
        self.rig, self.reader, self.target, self.floor, self.board_floor = rig, reader, target, float(shared_error_floor), float(bef)
        self.pl = ProbePlanner(rig, lib.prune(**prune) if prune else lib, obs, target=target, shared_error_floor=self.floor, prefer_profile=prefer_profile)
        self.fixed = {n: view_stats(rig, n) for n in rig.cams}
        self.views: list = []
        self.board_conf = 0.0
        self.P = np.full((64, 13), 1 / 13)

    def _fuse(self):
        out = self.reader.read_views(self.views)
        self.P = np.asarray(out.probs if hasattr(out, "probs") else out[0], float)
        bc = getattr(out, "board_conf", None)
        self.board_conf = float(bc) if bc is not None else board_conf(self.P)
        return self.P

    def certify(self):
        """-> dict(certified, conf (capped by the floor), attainable (the best possible board_conf at this floor), reason, unresolved = [(square, risk P(wrong), top class)] ranked by risk).
        'cannot certify' when (1 - floor)^64 < target: then no amount of probing helps and the squares to confirm by other means are the ranked list."""
        evidence = certified_conf(self.P, self.floor)                         # evidence product with the shared-error cap
        conf = certified_conf(self.P, self.floor, self.board_floor)           # ... and the board-level cap
        attain = min((1.0 - self.floor) ** 64, 1.0 - self.board_floor)
        risk = 1.0 - np.minimum(self.P.max(1), 1.0 - self.floor)
        order = np.argsort(-risk)
        unresolved = [(SQ[i], float(risk[i]), int(self.P[i].argmax())) for i in order if risk[i] > (1.0 - self.target) / 64]
        ok = conf >= self.target
        reason = "certified" if ok else (f"cannot certify: shared floor {self.floor:g} and board floor {self.board_floor:.3f} cap board_conf at {attain:.3f} < {self.target}" if attain < self.target else "more looks needed")
        return dict(certified=ok, conf=conf, evidence_conf=evidence, attainable=attain, reason=reason, unresolved=unresolved)

    def read_board(self, images: dict):
        self.views = [(img, cam, self.fixed[cam]["vis"] * self.fixed[cam]["in_frame"]) for cam, img in images.items()]
        return self._fuse()

    def plan_probe(self, P, q_now, max_views=12, leg=None):
        self.pl.update_visibility(P, n_boards=6)           # expected occlusion under the CURRENT beliefs
        self.pl._legs = {}                                   # legs depend on the pieces now on the board
        plan = self.pl.plan(P, q_now, max_views=max_views, leg=leg)
        lib = self.pl.lib
        return [WristPose(lib.q[j].copy(), lib.T[j].copy(), plan_sq, float(self.pl.obs.eta(lib.px[j, plan_sq], lib.el[j, plan_sq]).mean()), t, int(j))
                for j, plan_sq, t in zip(plan.views, plan.covered, plan.times)]

    def update(self, wrist_image, pose: WristPose):
        lib = self.pl.lib
        w = (lib.px[pose.lib_index] >= self.pl.obs.px_min) * (lib.vis[pose.lib_index] if lib.vis is not None else 1.0)
        from .capture import pose_cam_from_board
        from .reader_bridge import wrist_pose_arg
        T_mm = np.array(pose.T_robot_cam, float)
        T_mm[:3, 3] *= 1000.0
        R, t = pose_cam_from_board(self.rig, T_mm)
        self.views.append((wrist_image, "wrist", w, wrist_pose_arg(R, t)))     # read_view's pose-driven wrist mode: camera<-board in SQUARE units
        return self._fuse()
