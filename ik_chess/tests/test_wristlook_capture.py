"""Wrist-look capture on known positions (known_capture.py) and its scoring (score_wristlook.py): no arm, no twin, no GPU. A fake IO stands in for the rig:
the position list, the plan printout, the capture file layout (frames, poses, joint states, finished human board JSON in percep-model's format), the geometry the scorer
derives from a captured pose, the trigger rules, the look selection and the fusion bookkeeping."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.perception import capture as C  # noqa: E402
from ik_chess.perception import known_capture as KC  # noqa: E402
from ik_chess.perception import score_wristlook as S  # noqa: E402
from ik_chess.perception.rig import Rig  # noqa: E402


@pytest.fixture(scope="module")
def rig():
    return Rig.load()


def look_down(rig, cx, cy, h_mm):
    """T_robot<-cam (m) of a camera h_mm above board point (cx, cy) in square units, looking straight down, image up = +rank."""
    Rrb, o = C.board_frame(rig)
    pos = o + Rrb @ np.array([cx * rig.sq_mm, cy * rig.sq_mm, h_mm])
    T = np.eye(4)
    T[:3, :3] = Rrb @ np.diag([1.0, -1.0, -1.0])
    T[:3, 3] = pos / 1000.0
    return T


def synthetic_cov(rig, views=((2.5, 2.5), (5.5, 2.5), (4.0, 5.5))):
    T = np.stack([look_down(rig, cx, cy, 160.0) for cx, cy in views])
    q = np.tile(np.deg2rad([0.0, -30.0, 40.0, 10.0, 0.0]), (len(views), 1)) + np.arange(len(views))[:, None] * 0.01
    return C.Coverage(list(range(len(views))), q, T, np.zeros((len(views), 64)), np.zeros((len(views), 64)), np.ones((len(views), 64)))


class FakeIO:
    """capture_board's io: no hardware. Fixed frames are small random images; the wrist 'moves' to the coverage poses."""
    dry = True

    def __init__(self, rig, cov):
        self.rig, self.cov, self.k, self.t = rig, cov, -1, 0.0
        self.log = []

    def clock(self):
        return self.t

    def grab_fixed(self):
        rng = np.random.default_rng(0)
        return {c: rng.integers(0, 255, (48, 64, 3), dtype=np.uint8) for c in ("overhead", "diagonal")}

    def fixed_T_mm(self, cam):
        return self.rig.cams[cam].cam.T_rc

    def leave_home(self):
        self.k = -1                      # a new board starts the tour again
        self.log.append("leave_home")

    def go_view(self, q):
        self.k += 1
        self.t += 3.0
        self.log.append("go_view")

    def settle(self):
        self.t += 0.7

    def grab_wrist(self):
        return np.full((36, 64, 3), 90 + self.k, np.uint8), self.cov.T[self.k], np.append(self.cov.q[self.k], 0.5)

    def go_home(self):
        self.log.append("go_home")


# ------------------------------------------------------------------------------------------------ positions and plan
def test_default_positions_are_valid_and_inside_one_set():
    pos = KC.load_positions()
    assert len(pos) >= 3 and {"italian_open", "crowded_mixed", "tall_endgame"} <= {p["name"] for p in pos}
    limit = {1: 8, 2: 2, 3: 2, 4: 2, 5: 1, 6: 1}
    for p in pos:
        y = np.array(p["labels"])
        for c in range(1, 7):
            assert (y == c).sum() <= limit[c] and (y == c + 6).sum() <= limit[c], (p["name"], c)
        assert p["n_pieces"] == int((y > 0).sum())
        assert KC.diagram(p["labels"]).count("\n") == 8


def test_plan_lists_every_view_and_moves_nothing(rig, capsys, tmp_path):
    cov = synthetic_cov(rig)
    cov.save(tmp_path / "cov.npz")
    rep = KC.plan_report(cov, rig, KC.load_positions())
    assert rep["n_views"] == 3 and [v["view"] for v in rep["views"]] == [0, 1, 2]
    assert all(len(v["squares_seen"]) > 0 and 50 < v["elevation_deg"] < 90 for v in rep["views"])   # median over the squares seen well, camera straight above
    assert rep["robot_time_slow_s"] > rep["robot_time_fast_s"] > 0
    KC.main(["plan", "--coverage", str(tmp_path / "cov.npz"), "--out", str(tmp_path / "plan.json")])
    out = capsys.readouterr().out
    assert "italian_open" in out and "3 wrist views per position" in out
    assert json.loads((tmp_path / "plan.json").read_text())["n_views"] == 3


# ------------------------------------------------------------------------------------------------ capture file layout
def test_capture_writes_frames_poses_joints_and_a_finished_human_board(rig, tmp_path):
    cov = synthetic_cov(rig)
    io = FakeIO(rig, cov)
    sess = C.Session(tmp_path / "sessions", "20261201_1000_dry", set_name="stock_plastic")
    pos = KC.load_positions()[:2]
    files = KC.run_positions(io, rig, cov, sess, C.calib_version(rig), pos, prompt=False)
    assert len(files) == 2 and io.log.count("go_view") == 2 * len(cov.q) and io.log[:1] == ["leave_home"] and io.log[-1] == "go_home"
    cf = C.capture_format()
    for f, p in zip(files, pos):
        d = cf.validate(json.loads(f.read_text()))
        assert d["labels"] == p["labels"] and d["fen"] == p["fen"] and d["label_source"] == "human" and d["label_checked_by"] == KC.OPERATOR and d["position"] == p["name"]
        assert not d["blind"] and not d["prefilled_by_reader"]
        cams = [v["camera"] for v in d["views"]]
        assert cams == ["overhead", "diagonal"] + ["wrist"] * len(cov.q)
        d0 = f.parent / d["board_id"]
        assert (d0 / "overhead.jpg").exists() and (d0 / "diagonal.jpg").exists()
        for k, v in enumerate([v for v in d["views"] if v["camera"] == "wrist"]):
            assert (sess.root / v["image"]).exists() and v["image"].endswith(f"wrist_{k:02d}.jpg")
            assert len(v["wrist"]["joint_state"]) == 6 and v["wrist"]["cover_index"] == k
            assert np.array(v["pose"]["R"]).shape == (3, 3) and 50 < v["wrist"]["elevation_deg"] < 90
        assert not list(f.parent.glob("*.draft.json")) or all(g.name != f"board_{d['board_id']}.draft.json" for g in f.parent.glob("*.draft.json"))


# ------------------------------------------------------------------------------------------------ geometry of a captured pose
def test_scorer_projection_matches_the_calibrated_camera(rig):
    for cam in ("overhead", "diagonal"):
        c = rig.cams[cam].cam
        R, t = C.pose_cam_from_board(rig, c.T_rc)
        uv, z = S.project(R, t, c.K, [[0, 0, 0], [8, 8, 0]])
        ref = c.project(np.array([rig.bm.corners_mm["a1"], rig.bm.corners_mm["h8"]], float), distort=False)
        assert (z > 0).all() and np.allclose(uv[0], ref[0], atol=0.5)
        assert np.abs(uv[1] - ref[1]).max() < 6.0       # h8: the measured board is not exactly 8 x square_mm (a few px)


def test_square_geometry_wrist_looking_down(rig):
    T = look_down(rig, 3.5, 3.5, 100.0)
    T_mm = T.copy(); T_mm[:3, 3] *= 1000.0
    R, t = C.pose_cam_from_board(rig, T_mm)
    vis, px = S.square_geometry(R, t, rig.wrist_K, rig.wrist_size)
    assert vis[3 * 8 + 3] and vis[4 * 8 + 4] and px[28] > 70
    assert not vis[0] and not vis[63]                       # the far corners do not fit in the frame with the padding
    far = look_down(rig, 3.5, 3.5, 40.0)
    far_mm = far.copy(); far_mm[:3, 3] *= 1000.0
    R2, t2 = C.pose_cam_from_board(rig, far_mm)
    vis2, px2 = S.square_geometry(R2, t2, rig.wrist_K, rig.wrist_size)
    assert vis2.sum() < vis.sum() and px2[28] > px[28]      # closer: fewer squares, larger


# ------------------------------------------------------------------------------------------------ trigger, look selection, fusion
def test_flag_rules():
    p = np.full((64, 13), 0.01); p[:, 0] = 0.88
    p[5, 0], p[7, 0] = 0.995, 0.7
    assert set(S.flag_squares(p, ("thr", 0.9))) == set(range(64)) - {5}
    assert set(S.flag_squares(p, ("thr", 0.75))) == {7}
    assert list(S.flag_squares(p, ("topk", 1))) == [7]


def test_select_looks_greedy_cover_and_uncoverable():
    usable = np.zeros((3, 64), bool)
    usable[0, [1, 2, 3]], usable[1, [3, 4]], usable[2, [9]] = True, True, True
    chosen, left = S.select_looks([1, 2, 3, 4], usable)
    assert chosen == [0, 1] and left == []
    chosen, left = S.select_looks([1, 40], usable)
    assert chosen == [0] and left == [40]                    # nothing sees square 40: reported, never invented
    assert S.select_looks([], usable) == ([], [])


def _board(y, bid="b1"):
    return dict(board_id=bid, position="demo", labels=[int(v) for v in y])


def test_close_look_repairs_a_wrong_fixed_read_and_counts_looks():
    rng = np.random.default_rng(0)
    y = np.zeros(64, int); y[[9, 10, 11, 20, 21]] = [1, 3, 9, 2, 8]
    sharp = np.full((64, 13), 0.01 / 12); sharp[np.arange(64), y] = 0.99
    fixed = sharp.copy()
    fixed[10] = 0.01 / 12; fixed[10, 1] = 0.55; fixed[10, 3] = 0.44          # bishop read as pawn, unsure
    wrist_good = sharp.copy()
    reads = [dict(view=0, camera="overhead", probs=fixed, vis=np.ones(64, bool), px=np.full(64, 50.0), el=np.nan),
             dict(view=1, camera="diagonal", probs=fixed, vis=np.ones(64, bool), px=np.full(64, 50.0), el=np.nan)]
    vis = np.zeros(64, bool); vis[[9, 10, 11]] = True
    reads.append(dict(view=2, camera="wrist", probs=wrist_good, vis=vis, px=np.full(64, 150.0), el=55.0))
    reads.append(dict(view=3, camera="wrist", probs=wrist_good, vis=np.zeros(64, bool), px=np.zeros(64), el=40.0))
    r = S.score_board(_board(y), reads)
    assert r["fixed"]["piece_ok"] < r["fixed"]["occ"] and not r["fixed"]["exact"]
    a = r["p<0.9"]
    assert a["flags"] >= 1 and a["looks"] == 1 and a["uncovered_flags"] == 0 and a["exact"] and a["flag_errors"] == 1
    assert r["all_wrist"]["exact"] and r["all_wrist"]["looks"] == 2
    agg = S.aggregate([r])
    assert agg["p<0.9"]["looks_per_board"] == 1 and agg["p<0.9"]["exact_pct"] == 100 and agg["fixed"]["exact_pct"] == 0
    assert "p<0.9" in S.markdown([r])


def test_read_board_uses_poses_and_the_reader_stub(rig, tmp_path):
    import cv2
    cov = synthetic_cov(rig)
    io = FakeIO(rig, cov)
    sess = C.Session(tmp_path / "sessions", "20261201_1000_dry")
    f = KC.run_positions(io, rig, cov, sess, C.calib_version(rig), KC.load_positions()[:1], prompt=False)[0]
    board = json.loads(f.read_text())
    seen = []

    class Stub:
        def read(self, im, camera, K, dist, R, t):
            seen.append((camera, im.shape, np.asarray(R).shape))
            p = np.full((64, 13), 1 / 13)
            return p

    intr = {c: (rig.cams[c].cam.K, rig.cams[c].cam.dist, tuple(rig.cams[c].size)) for c in ("overhead", "diagonal")}
    intr["wrist"] = (np.asarray(rig.wrist_K, float), np.zeros(5), tuple(rig.wrist_size))
    reads = S.read_board(board, sess.root, Stub(), intr)
    assert [r["camera"] for r in reads] == ["overhead", "diagonal", "wrist", "wrist", "wrist"] and len(seen) == 5
    assert all(r["vis"].any() for r in reads if r["camera"] == "wrist")
