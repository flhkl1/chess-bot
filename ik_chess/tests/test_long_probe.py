"""long_probe.py (offline conversion + scoring of the hand-guided wrist-probe session on the long follower): no arm, no camera, no GPU.
Pose-chain pieces are checked against geometry we can compute independently; the end-to-end LeRobot-dataset path uses real photos from calib/ as frames
(no synthetic board images), only the joint-state time series is constructed."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.perception import long_probe as L  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]


def test_find_stills_holds_and_moves():
    fps = 30
    s = np.zeros((300, 6))
    s[60:120, 0] = np.linspace(0, 40, 60)          # move
    s[120:200, 0] = 40.0                           # hold 2.7 s
    s[200:230, 1] = np.linspace(0, 30, 30)         # move
    s[230:, 1] = 30.0                              # hold 2.3 s
    st = L.find_stills(s, fps)
    assert len(st) == 3 or len(st) == 2            # the opening hold counts as a still (the parked frame)
    assert all(b - a >= fps for a, b in st)
    assert not any(a < 100 < b - 1 and a > 60 for a, b in st)        # nothing is called still in the middle of the first move


def test_find_stills_rejects_slow_drift_and_short_pause():
    s = np.zeros((200, 6)); s[:, 2] = np.linspace(0, 20, 200)       # 0.1 deg/frame: 1.5 deg per 0.5 s window
    assert L.find_stills(s, 30) == []
    s = np.zeros((200, 6)); s[:, 0] = np.where(np.arange(200) % 40 < 10, 0, 10 * (np.arange(200) % 40)); s[:, 0] += 100 * (np.arange(200) // 40)
    assert L.find_stills(s, 30) == []


def test_board_from_corners_recovers_frame():
    rng = np.random.default_rng(0)
    th = 0.4
    ex = np.array([np.cos(th), np.sin(th), 0.0]); ey = np.array([-np.sin(th), np.cos(th), 0.0]); o = np.array([300.0, -120.0, 15.0]); sq = 27.0
    tips = {k: o + ex * x * sq + ey * y * sq + rng.normal(0, 0.3, 3) for k, (x, y) in dict(a1=(0, 0), h1=(8, 0), h8=(8, 8), a8=(0, 8)).items()}
    b = L.board_from_corners(tips)
    assert abs(b["sq_mm"] - sq) < 0.2 and b["residual_mm"] < 1.0
    assert np.allclose(b["ex"], ex, atol=0.01) and np.allclose(b["ez"], [0, 0, 1], atol=0.02) and np.allclose(b["origin_mm"], o, atol=1.0)


def test_board_from_corners_rejects_wrong_order():
    tips = dict(a1=(0, 0, 0), h1=(0, 216, 0), h8=(216, 216, 0), a8=(216, 0, 0))     # a mirrored board (touched a1, a8, h8, h1)
    with pytest.raises(ValueError):
        L.board_from_corners({k: np.array(v, float) for k, v in tips.items()})


def test_pose_cam_from_board_roundtrip():
    """A camera 150 mm above square (4,4) looking straight down: the board centre must project to the principal point, and a point one square away to fx * sq / depth."""
    board = dict(origin_mm=[300.0, -120.0, 15.0], ex=[1, 0, 0], ey=[0, 1, 0], ez=[0, 0, 1], sq_mm=27.0)
    T = np.eye(4); T[:3, :3] = np.diag([1.0, -1.0, -1.0]); T[:3, 3] = (np.array(board["origin_mm"]) + np.array([4 * 27.0, 4 * 27.0, 150.0])) / 1000.0
    R, t = L.pose_cam_from_board(T, board)
    K = np.array([[500.0, 0, 640], [0, 500.0, 360], [0, 0, 1]])
    def px(x, y):
        X = R @ np.array([x, y, 0.0]) + t; u = K @ X; return u[:2] / u[2]
    assert np.allclose(px(4, 4), [640, 360], atol=1e-6)
    assert np.allclose(px(5, 4) - px(4, 4), [500 * 27.0 / 150.0, 0], atol=1e-6)
    assert t[2] == pytest.approx(150.0 / 27.0)                       # t is in SQUARE units


def test_deg_to_model_rad_inverts_teleop_map():
    """The follower step of leader_stock.common.teleop_map: goal raw = deg*4095/360 + mid_F ; model rad = JOINT_MID_RAD + (goal - 2048)/TICK_PER_RAD."""
    cm = L._common()
    mid_f = np.array([2060.0, 2040.0, 2100.0, 2000.0, 2048.0])
    deg = np.array([10.0, -20.0, 30.0, 5.0, 0.0])
    q = L.deg_to_model_rad(deg, mid_f)
    assert np.allclose(q, cm.JOINT_MID_RAD[:5] + (deg * 4095 / 360 + mid_f - 2048) / cm.TICK_PER_RAD)
    assert np.allclose(L.deg_to_model_rad(np.zeros(5), np.full(5, 2048.0)), cm.JOINT_MID_RAD[:5])    # the middle pose reads 0 deg


def test_overhead_pose_from_corners():
    import cv2
    K = np.array([[900.0, 0, 640], [0, 900.0, 360], [0, 0, 1]]); dist = np.zeros(5)
    rv = np.array([0.3, 0.1, 0.0]); tv = np.array([-4.0, -3.0, 15.0])
    obj = np.array([[0, 0, 0], [8, 0, 0], [8, 8, 0], [0, 8, 0]], float)
    px = cv2.projectPoints(obj, rv, tv, K, dist)[0].reshape(-1, 2)
    R, t, rms = L.overhead_pose(px, K, dist)
    assert rms < 1e-3 and np.allclose(R, cv2.Rodrigues(rv)[0], atol=1e-3) and np.allclose(t, tv, atol=1e-2)


class Stub:
    """reader: argmax is whatever we put in the table; wrist views see everything."""
    def __init__(self, table): self.table = table
    def read(self, im, camera, K, dist, R, t): return self.table[camera]


def onehot(cls, p=0.9):
    P = np.full((64, 13), (1 - p) / 12); P[np.arange(64), cls] = p; return P


def test_per_square_reports_fixes_and_new_errors():
    from ik_chess.perception import score_wristlook as S
    y = np.zeros(64, int); y[[0, 1, 9]] = [4, 3, 1]
    fixed = onehot(y, 0.97); fixed[1] = np.eye(13)[1] * 0.5 + 0.5 / 13; fixed[1, 3] = 0.1 + 0.0       # square b1: reader unsure, wrong (top-1 = pawn(1))
    fixed[1] /= fixed[1].sum()
    wrist = onehot(y, 0.9)                                        # the wrist read is right everywhere
    reads = [dict(view=0, camera="overhead", probs=fixed, vis=np.ones(64, bool), px=np.full(64, 200.0), el=np.nan),
             dict(view=1, camera="wrist", probs=wrist, vis=np.ones(64, bool), px=np.full(64, 200.0), el=50.0)]
    out = L.per_square(dict(labels=y.tolist()), reads, rules=[("p<0.9", ("thr", 0.9))])["p<0.9"]
    assert out["flagged"] and "b1" in out["flagged"]
    assert out["errors_after"] <= out["errors_before"] and not out["new_errors"]
    assert out["looks"] == 1


def test_stills_to_board_end_to_end(tmp_path):
    """A tiny REAL LeRobot dataset (real photos of the rig as the frames, a constructed joint-state series), through stills -> touch -> build."""
    pytest.importorskip("lerobot")
    import cv2
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    ov, wr = cv2.imread(str(ROOT / "calib" / "pieces_overhead.jpg")), cv2.imread(str(ROOT / "calib" / "pieces_diagonal.jpg"))
    if ov is None or wr is None:
        pytest.skip("calib photos not in this checkout")
    ov, wr = cv2.resize(ov, (320, 180)), cv2.resize(wr, (320, 180))
    feats = {"observation.state": dict(dtype="float32", shape=(6,), names=[f"{j}.pos" for j in L.JOINTS]),
             "observation.images.overhead": dict(dtype="video", shape=(180, 320, 3), names=["height", "width", "channels"]),
             "observation.images.wrist": dict(dtype="video", shape=(180, 320, 3), names=["height", "width", "channels"])}
    root = tmp_path / "long_probe_ds"
    ds = LeRobotDataset.create("local/long_probe_ds", 30, root=root, features=feats, use_videos=True)
    pose_a, pose_b = np.zeros(6), np.array([5.0, -20.0, 25.0, 10.0, 0.0, 0.0])
    for e, (pa, pb) in enumerate([(pose_a, pose_b)]):
        for i in range(150):
            s = pa if i < 60 else (pb if i >= 90 else pa + (pb - pa) * (i - 60) / 30)
            ds.add_frame(dict(**{"observation.state": s.astype(np.float32), "observation.images.overhead": ov[:, :, ::-1], "observation.images.wrist": wr[:, :, ::-1]}, task="x"))
        ds.save_episode()
    ds.finalize()
    out = tmp_path / "stills"
    rows = L.stills_from_dataset(root, out, follower_calib=None, log=lambda *_: None)
    assert [r["episode"] for r in rows] == [0, 0] and (out / "stills.json").exists()
    assert np.allclose(rows[0]["state_deg"][:2], [0, 0], atol=0.6) and np.allclose(rows[1]["state_deg"][:3], [5, -20, 25], atol=0.6)
    # --- the same dataset through the long-arm FK + hand-eye into a finished, validated paired-capture board
    cal = tmp_path / "follower.json"
    cal.write_text(json.dumps({j: dict(id=i + 1, drive_mode=0, homing_offset=0, range_min=1000, range_max=3096) for i, j in enumerate(L.JOINTS)}))
    rows = L.stills_from_dataset(root, out, follower_calib=str(cal), log=lambda *_: None)
    assert len(rows[0]["tip_mm"]) == 3
    board = dict(origin_mm=[250.0, -110.0, 0.0], ex=[0, 1, 0], ey=[-1, 0, 0], ez=[0, 0, 1], sq_mm=27.0)
    (tmp_path / "board.json").write_text(json.dumps(board))
    fen = "r1bqkb1r/pppp1ppp/2n2n2/4p3/2B1P3/5N2/PPPP1PPP/RNBQK2R"
    p = L.build_board(out / "stills.json", tmp_path / "board.json", 0, "italian_open", fen, tmp_path / "sess", [[300, 500], [900, 520], [850, 150], [350, 140]], min_sharp=0.0, log=lambda *_: None)
    from ik_chess.perception import capture as C
    b = C.capture_format().validate(json.loads(p.read_text()))
    assert [v["camera"] for v in b["views"]] == ["overhead", "wrist"] and b["label_source"] == "human"
    assert (p.parent / f"overlay_{b['board_id']}.jpg").exists()
    assert np.array(b["views"][1]["pose"]["R"]).shape == (3, 3)
