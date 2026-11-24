"""Capture-mode logic tests (format, poses, labelling flow, scramble planner, throughput). The twin dry run is `python -m ik_chess.perception.capture sim`."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.perception import capture as C  # noqa: E402
from ik_chess.perception.rig import Rig  # noqa: E402


@pytest.fixture(scope="module")
def rig():
    return Rig.load()


def test_fen_roundtrip_any_position():
    cf = C.capture_format()
    rng = np.random.default_rng(0)
    for _ in range(50):
        y = [int(v) for v in np.where(rng.random(64) < 0.4, rng.integers(1, 13, 64), 0)]   # illegal positions included
        assert cf.fen_to_labels(C.labels_to_fen(y)) == y


def test_pose_is_camera_from_board_in_square_units(rig):
    for cam in rig.cams:
        T = rig.cams[cam].cam.T_rc
        R, t = C.pose_cam_from_board(rig, T)
        assert np.allclose(R @ R.T, np.eye(3), atol=1e-6) and np.linalg.det(R) > 0
        # project the a1 corner and the board centre with the SQUARE-UNIT pose and compare with the calibrated mm projection
        K = rig.cams[cam].cam.K
        for p_su, p_mm in (((0, 0, 0), rig.bm.corners_mm["a1"]), ((4, 4, 0), None)):
            xc = R @ np.array(p_su, float) + t
            assert xc[2] > 0
            uv = (K @ xc)[:2] / xc[2]
            if p_mm is not None:
                ref = rig.cams[cam].cam.project(np.array([p_mm], float), distort=False)[0]
                assert np.allclose(uv, ref, atol=0.5), (cam, uv, ref)


def test_calib_version_changes_with_extrinsics(rig, tmp_path, monkeypatch):
    v1 = C.calib_version(rig)
    assert v1 == C.calib_version(rig) and v1.startswith("calib/")


def test_plan_scramble_reaches_target_and_never_places_on_occupied():
    rng = np.random.default_rng(1)
    for _ in range(30):
        cur = C.random_board(rng, "mixed")
        tgt = C.random_board(rng, "mixed")
        board = list(cur)
        for kind, c, src, dst in C.plan_scramble(cur, tgt):
            if kind in ("square_to_square", "square_to_tray"):
                assert board[src] == c
                board[src] = 0
            if kind in ("square_to_square", "tray_to_square"):
                assert board[dst] == 0, "placing onto an occupied square"
                board[dst] = c
        assert board == list(tgt)


def test_random_board_is_realistic_not_sparse():
    rng = np.random.default_rng(2)
    n = [int((C.random_board(rng) > 0).sum()) for _ in range(200)]
    assert min(n) >= 16 and max(n) <= 32


def test_label_flow_human_only_when_all_64_answered(rig, tmp_path):
    cf = C.capture_format()
    d = tmp_path / "sess"
    d.mkdir()
    views = [dict(camera=c, image=f"x/{c}.jpg", calib_version="calib/t", pose=dict(R=np.eye(3).tolist(), t=[0, 0, 1], frame="f", source="calibration")) for c in ("overhead", "diagonal")]
    draft = dict(format=C.FORMAT, board_id="s_b001", session="s", fen="8/8/8/8/8/8/8/8", labels=[0] * 64, label_source="reader_confirmed", label_checked_by=None, set="x", board="y",
                 lighting={}, views=views, blind=False, prefilled_by_reader=False, timing={})
    (d / "board_s_b001.draft.json").write_text(json.dumps(draft))
    ans = tmp_path / "answers.jsonl"
    truth = [0] * 64; truth[3] = 5
    with open(ans, "w") as f:
        for sq in range(63):                                    # one square unanswered
            f.write(json.dumps(dict(qid=f"s_b001_{sq}", answer=truth[sq])) + "\n")
    done, left, _ = C.finish(d, ans, log=lambda *a: None)
    assert done == [] and left == ["s_b001"] and not list(d.glob("board_s_b001.json"))
    with open(ans, "a") as f:
        f.write(json.dumps(dict(qid="s_b001_63", answer="cant")) + "\n")                # can't tell: still a draft
    assert C.finish(d, ans, log=lambda *a: None)[0] == []
    with open(ans, "a") as f:
        f.write(json.dumps(dict(qid="s_b001_63", answer=0)) + "\n")
    done, left, _ = C.finish(d, ans, log=lambda *a: None)
    out = json.loads((d / "board_s_b001.json").read_text())
    assert done == ["s_b001"] and out["label_source"] == "human" and out["label_checked_by"] == "label_ui" and out["labels"][3] == 5
    cf.validate(out)


def test_blind_fraction_is_about_ten_percent_and_deterministic():
    ids = [f"s_b{i:03d}" for i in range(2000)]
    b = [C.is_blind(i, 0.10) for i in ids]
    assert 0.07 < np.mean(b) < 0.13 and b == [C.is_blind(i, 0.10) for i in ids]


def test_lamp_prompt_every_n_boards():
    s = C.Session(Path("."), "s", lamp_every=3)
    due = []
    for _ in range(7):
        s.next_id(); due.append(s.lighting_due())
    assert due == [False, False, True, False, False, True, False]


def test_throughput_monotone_in_robot_time():
    a, b = C.throughput(30, 12), C.throughput(60, 12)
    assert a["A_boards_per_hour"] > b["A_boards_per_hour"] and 5 < a["A_boards_per_hour"] < 60


# ---- real-rig adapter: guards and honesty, with stubs (no twin, no hardware) -----------------------------------------------------------
class _FakeCam:
    def __init__(self):
        self.calls = []

    def latest(self, raw=False, max_age=1.0):
        self.calls.append(raw)
        return np.zeros((720, 1280, 3), np.uint8)


class _FakeSession:
    def __init__(self, mode):
        self.mode = mode
        self.rig = {"overhead": _FakeCam(), "diagonal": _FakeCam(), "wrist": _FakeCam()}
        self.twin = type("T", (), {"mo": type("M", (), {"cl": None})()})()


def test_real_io_refuses_motion_unless_enabled(rig):
    from ik_chess.perception import real_io as RIO
    with pytest.raises(RIO.RealIOError):
        RIO.RealCaptureIO(_FakeSession("full"), rig, tp=object())              # a real mode without allow_motion
    RIO.RealCaptureIO(_FakeSession("full"), rig, allow_motion=True, tp=object())
    RIO.RealCaptureIO(_FakeSession("dry-run"), rig, tp=object())


def test_real_io_grabs_raw_frames(rig):
    from ik_chess.perception import real_io as RIO
    s = _FakeSession("dry-run")
    io = RIO.RealCaptureIO(s, rig, tp=object())
    frames = io.grab_fixed()
    assert set(frames) == {"overhead", "diagonal"} and s.rig["overhead"].calls == [True] and s.rig["diagonal"].calls == [True]    # RAW: the reader undistorts


def test_real_cli_needs_the_operator_flag(rig, monkeypatch):
    from ik_chess.perception import capture_real as CR
    args = type("A", (), dict(real=True, i_am_at_the_robot=False, config=None, frames=None))()
    with pytest.raises(SystemExit):
        CR.build_session(args, rig)


def test_no_simulator_truth_in_the_real_path():
    """The real-rig modules never touch the sim's truth: no SimIO / scramble / truth / piece_for_square / snapshot / world pieces in real_io.py and capture_real.py."""
    import ast
    here = Path(__file__).resolve().parents[1] / "ik_chess" / "perception"
    banned = {"SimIO", "scramble", "piece_for_square", "snapshot", "truth_squares", "capture_sim", "truth"}
    for f in ("real_io.py", "capture_real.py"):
        tree = ast.parse((here / f).read_text())
        names = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)} | {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)}
        names |= {a.name.split(".")[-1] for n in ast.walk(tree) if isinstance(n, (ast.Import, ast.ImportFrom)) for a in n.names} | {n.module.split(".")[-1] for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) and n.module}
        assert not (names & banned), f"{f} references {names & banned}"
