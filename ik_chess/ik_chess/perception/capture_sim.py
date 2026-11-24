"""SimIO: the capture loop against the physics twin (dry run; the real arm is never commanded). Frames are RENDERED from the calibrated camera poses (fixed rig cameras
and the hand-eye wrist pose) so the pipeline, poses and file format are exercised; the images are NOT a recognition test (sim renders never are)."""
from __future__ import annotations

import json
import os
import time
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from ik_chess import arm as _arm  # noqa: E402

from . import capture as C  # noqa: E402
from .housing_check import ExplicitMonitor, build_variant
from .probe_planner import Library  # noqa: E402
from .rig import Rig  # noqa: E402
from .transit import TransitPlanner  # noqa: E402
from .twin_session import usable_library  # noqa: E402
from .wrist_library import cam_pose_real  # noqa: E402


class SimIO:
    def __init__(self, tw, rig: Rig, size=(1280, 720)):
        self.tw, self.rig, self.size = tw, rig, size
        self.w, self.mo, self.cl = tw.w, tw.mo, tw.mo.cl
        self.tp = TransitPlanner(tw)
        self.r = mujoco.Renderer(self.w.m, size[1], size[0])
        self.cid = self.w.m.camera("view2").id
        self.contacts = {}
        self.arm_g = set(self.cl.arm_g.tolist())
        self.piece_g = {int(g): n for n, gs in self.cl.piece_g.items() for g in gs}
        tw.srv.hooks.append(self._hook)
        self.mon = ExplicitMonitor(tw)
        tw.srv.hooks.append(self.mon.hook)
        self.truth = None

    def _hook(self, s):
        d = self.w.d
        for i in range(d.ncon):
            g1, g2 = int(d.contact.geom1[i]), int(d.contact.geom2[i])
            for a, b in ((g1, g2), (g2, g1)):
                if a in self.arm_g and b in self.piece_g and d.contact.dist[i] < 0.0005:
                    self.contacts[(self.cl.pm.geom(a).name, self.piece_g[b])] = float(d.contact.dist[i])

    # -- the human's job, simulated: place the physical set on the board per `truth` (class per square), the rest in the trays ----------------------------------
    def scramble(self, truth, rng):
        tw, w = self.tw, self.w
        tw._begin(np.asarray(_arm.HOME_Q, float).copy(), chess.Board())
        bodies = {}
        for n in w.names:
            bodies.setdefault(C.CLS_OF[w.typ[n]] + (0 if w.white[n] else 6), []).append(n)
        used = set()
        for k, n in enumerate(w.names):
            w.put(n, (2.0 + 0.1 * (k % 8), 2.0 + 0.1 * (k // 8)), 0.0)
        for s in range(64):
            c = int(truth[s])
            if c:
                n = next(x for x in bodies[c] if x not in used)
                used.add(n)
                w.put(n, w.L.square_xy(C.SQ[s]) + rng.uniform(-0.002, 0.002, 2), float(rng.uniform(0, 2 * np.pi)))
        mujoco.mj_forward(w.m, w.d)
        tw.srv.wait(0.6)
        self.truth = np.array(truth)
        self.contacts.clear()
        self.mon.reset()
        self.before = w.snapshot()

    # -- cameras ----------------------------------------------------------------------------------------------------------------------
    def _render(self, T_real_cv_m, K):
        L = self.tw.L
        R, t = T_real_cv_m[:3, :3], T_real_cv_m[:3, 3]
        if L.scene_tilt:
            Rt, Cc = np.asarray(L.scene_tilt, float).reshape(3, 3), np.asarray(L.tilt_center, float)
            R, t = Rt @ R, Cc + Rt @ (t - Cc)
        Rmj = R @ np.diag([1.0, -1.0, -1.0])
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, Rmj.flatten())
        m = self.w.m
        m.cam_pos[self.cid], m.cam_quat[self.cid], m.cam_fovy[self.cid] = t, q, np.degrees(2 * np.arctan(self.size[1] / 2 / K[1, 1]))
        mujoco.mj_forward(m, self.w.d)
        self.r.update_scene(self.w.d, camera="view2")
        return self.r.render().copy()

    def fixed_T_mm(self, cam):
        return self.rig.cams[cam].cam.T_rc

    def grab_fixed(self):
        out = {}
        for name, fc in self.rig.cams.items():
            T = np.array(fc.cam.T_rc, float)
            T[:3, 3] /= 1000.0
            out[name] = self._render(T, fc.cam.K)
        return out

    def wrist_T(self):
        return cam_pose_real(self.tw, self.rig.mount, np.asarray(self.tw.srv.q(), float)[:5])

    def grab_wrist(self):
        T = self.wrist_T()
        return self._render(T, self.rig.wrist_K), T, np.asarray(self.tw.srv.q(), float)

    # -- the arm: only checked legs ----------------------------------------------------------------------------------------------------
    def clock(self):
        return self.tw.srv.t

    def leave_home(self):
        self.mo.leave_home(); self.mo.flush()

    def go_view(self, q):
        qa = self.mo.q_now()[:5]
        path = self.tp.leg(qa, np.asarray(q, float))
        if path is None:
            raise RuntimeError("no collision-checked leg to a coverage view (re-plan the coverage set for this layout)")
        self.mo._go(path)

    def settle(self):
        self.tw.srv.wait(0.7)

    def go_home(self):
        self.mo.go_home()

    def check_clean(self):
        return dict(contacts={f"{a}|{b}": d for (a, b), d in self.contacts.items()}, knocked=self.w.knocked(self.before, ()), min_dist_mm=self.mon.report_mm())


def run_sim(a):
    rig = Rig.load()
    t0 = time.time()
    tw = build_variant(rig, a.variant)
    io = SimIO(tw, rig)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    cov_path = Path(a.coverage) if a.coverage else out / "coverage.npz"
    if cov_path.exists():
        cov = C.Coverage.load(cov_path)
    else:
        lib = usable_library(tw, Library.load(a.lib), max_size=2000, per_square=16)
        q_ready = tw.mo.ready_pose()[:5]
        cov = C.coverage_set(rig, lib, q_ready, leg=io.tp.leg)
        cov.save(cov_path)
    cal = C.calib_version(rig)
    sess = C.Session(out / "sessions", time.strftime("%Y%m%d_%H%M", time.localtime()) + "_sim", lamp="sim_render", lamp_every=10)
    rng = np.random.default_rng(a.seed)
    kinds = ["mixed", "mixed", "legal"] + ["mixed"] * 50
    res = []
    for k in range(a.boards):
        truth = C.random_board(rng, kinds[k])
        io.scramble(truth, rng)
        bid = C.capture_board(io, rig, cov, sess, cal)
        chk = io.check_clean()
        res.append(dict(board_id=bid, n_pieces=int((truth > 0).sum()), kind=kinds[k], **chk, truth=truth.tolist(), robot_s=json.loads((sess.root / sess.session_id / f"board_{bid}.draft.json").read_text())["timing"]["robot_s"]))
        assert not chk["contacts"] and not chk["knocked"], chk
    sdir = sess.root / sess.session_id
    # label_ui queue (blind boards without guesses), a SIMULATED human answers from the placement truth through the same answers.jsonl path, then finish
    q, n = C.make_queue(sdir, rig, out / "queue")
    ans = out / "queue" / "answers.jsonl"
    with open(ans, "w") as f:
        for r in res:
            for sq in range(64):
                f.write(json.dumps(dict(qid=f"{r['board_id']}_{sq}", answer=int(r["truth"][sq]), ts=time.time())) + "\n")
    done, left, bias = C.finish(sdir, ans)
    cf = C.capture_format()
    for p in sdir.glob("board_*.json"):
        cf.validate(json.loads(p.read_text()))
    wall = time.time() - t0
    n_views = len(cov.q)
    rob = float(np.median([r["robot_s"] for r in res]))
    summ = dict(note_bias="bias stats are meaningless in the dry run: no reader prefill, the simulated human answers from the placement truth", boards=res_clean(res), finished=done, left=left, queue_items=n, bias=bias, coverage=cov.report, n_views=n_views, median_robot_s=rob, wall_s=wall)
    summ["throughput_A"] = C.throughput(rob, n_views)
    json.dump(summ, open(out / "summary.json", "w"), indent=1)
    print(json.dumps({k: v for k, v in summ.items() if k != "boards"}, indent=1))
    # Mode B timing: one pick + place of a pawn between two squares, measured in the twin
    try:
        mb = time_pick_place(io)
        summ["mode_b_pick_place_s"] = mb
        summ["throughput_B_20_moves"] = C.throughput(rob, n_views, move_s=mb, n_moves=20)
        json.dump(summ, open(out / "summary.json", "w"), indent=1)
        print("mode B pick+place:", mb, summ["throughput_B_20_moves"])
    except Exception as e:                                   # noqa: BLE001
        print("mode B timing failed:", repr(e))


def res_clean(res):
    return [{k: v for k, v in r.items() if k != "truth"} for r in res]


def time_pick_place(io):
    """Seconds of simulated arm time for one pawn move square -> empty square, using the planner's own pick/place skills (Mode B's unit move)."""
    tw, w, mo = io.tw, io.w, io.mo
    tw._begin(np.asarray(_arm.HOME_Q, float).copy(), chess.Board())          # standard position: e2 -> e4
    src, dst = w.L.square_xy("e2"), w.L.square_xy("e4")
    name = w.piece_for_square("e2")
    t0 = tw.srv.t
    mo.pick(name, src)
    mo.place(dst, where=("sq", "e4"), target_label="e4")
    mo.go_home()
    return float(tw.srv.t - t0)
