"""The calibration procedure's maths and its question protocol (ik_chess/real/calib_fit.py, calibrate.py; docs/CALIBRATION.md).

Each test is a way the Dec 9 setup went wrong, or could: the board moved by more than a square's half, one anchor taught over
the neighbouring square, a scale error from the arm's kinematics, anchors bunched together, and a stale answer from the
monitoring agent landing on a newer question."""
import json
import threading
import time

import numpy as np
import pytest

from real import calib_fit as CF
from real import calibrate as CAL

SQ = 42.0
FEN_NF3 = "rnbqkbnr/pppppppp/8/8/8/5N2/PPPPPPPP/RNBQKB1R b KQkq - 1 1"


def make_model(cx=0.0, cy=400.0, yaw_files=180.0, sq=SQ, z=26.8):
    """A board model like the long rig's: the arm plays Black, rank 8 nearer to the arm, files run along -x."""
    from board_geometry import BoardModel
    f = np.array([np.cos(np.radians(yaw_files)), np.sin(np.radians(yaw_files)), 0.0])
    r = np.array([-f[1], f[0], 0.0])
    c = np.array([cx, cy, z])
    a1 = c - 4 * sq * f - 4 * sq * r
    corners = {"a1": a1, "h1": a1 + 8 * sq * f, "h8": a1 + 8 * sq * (f + r), "a8": a1 + 8 * sq * r}
    return BoardModel(corners_mm={k: v.tolist() for k, v in corners.items()}, corner_sigma_mm={}, square_mm=sq,
                      top_surface_z_mm=z, normal=[0, 0, 1], yaw_deg=yaw_files, center_mm=c.tolist(),
                      files_dir=f.tolist(), ranks_dir=r.tolist(), views_used=[], reproj_rms_px={}, method="t")


def moved(bm, names, dxy=(25.0, -18.0), yaw_deg=4.0, scale=1.0):
    """Where each square's centre really is after the board was turned by yaw_deg about its centre and shifted by dxy (mm)."""
    c = np.asarray(bm.center_mm, float)[:2]
    a = np.radians(yaw_deg)
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    out = {}
    for n in names:
        p = np.asarray(bm.square_center(n), float)
        out[n] = [*(c + scale * R @ (p[:2] - c) + np.asarray(dxy, float)), p[2]]
    return out


def statuses(rep):
    return {g["name"]: g["status"] for g in rep["gates"]}


ANCHORS = ["a3", "h3", "h6", "a6"]
ALL = [f + str(r) for f in "abcdefgh" for r in range(1, 9)]


def test_fit_recovers_a_board_moved_more_than_half_a_square():
    """Dec 9: the board was bumped by about a square. The automatic tools need the model within half a square (21 mm);
    the taught fit must not."""
    bm = make_model()
    new, rep = CF.anchor_fit(bm, moved(bm, ANCHORS), hover_mm=0.0)
    truth = moved(bm, ALL)
    err = max(np.hypot(*(np.asarray(new.square_center(n))[:2] - np.asarray(truth[n])[:2])) for n in ALL)
    assert err < 0.5, f"a square is {err:.2f} mm from where it really is"
    assert all(s == "PASS" for s in statuses(rep).values()), rep["gates"]
    assert abs(abs(rep["yaw_deg"]) - 4.0) < 0.05


def test_an_anchor_taught_over_the_neighbouring_square_is_named():
    """One anchor centred on the wrong square: the fit must FAIL and say which anchor to re-teach."""
    bm = make_model()
    taught = moved(bm, ANCHORS)
    taught["h6"] = moved(bm, ["g6"])["g6"]
    _, rep = CF.anchor_fit(bm, taught)
    st = statuses(rep)
    assert "FAIL" in st.values()
    named = [g for g in rep["gates"] if "disagrees" in g["name"]]
    assert named and "h6" in named[0]["name"] and named[0]["status"] == "FAIL", rep["gates"]


def test_a_scale_error_fails():
    """The taught squares 3 % too far apart: the kinematics (not the board) are off. A rigid fit would hide it in
    residuals that look small near the anchors and large elsewhere."""
    bm = make_model()
    _, rep = CF.anchor_fit(bm, moved(bm, ANCHORS, dxy=(0, 0), yaw_deg=0.0, scale=1.03))
    assert [s for n, s in statuses(rep).items() if n.startswith("taught square size")] == ["FAIL"]


def test_bunched_anchors_fail_the_spread_gate():
    bm = make_model()
    _, rep = CF.anchor_fit(bm, moved(bm, ["c3", "d3", "c4"]))
    assert [s for n, s in statuses(rep).items() if n.startswith("anchor spread")] == ["FAIL"]


def test_fewer_than_three_anchors_refused():
    bm = make_model()
    with pytest.raises(ValueError):
        CF.anchor_fit(bm, moved(bm, ["a3", "h6"]))


def test_parse_jog_board_and_robot_axes():
    f, r = [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]
    assert np.allclose(CF.parse_jog("f+10", f, r), [-0.010, 0, 0])
    assert np.allclose(CF.parse_jog("f+3 r-2", f, r), [-0.003, 0.002, 0])
    assert np.allclose(CF.parse_jog("x+5, z-1.5", f, r), [0.005, 0, -0.0015])
    for bad in ("", "f+", "hello", "f 3", "cam"):
        assert CF.parse_jog(bad, f, r) is None, bad


def test_choose_anchors_are_empty_and_spread():
    import chess
    assert CF.choose_anchors(None) == ["a3", "h3", "h6", "a6"]
    for fen in (FEN_NF3, "r1bqkb1r/pppp1ppp/2n2n2/4p3/2B1P3/5N2/PPPP1PPP/RNBQK2R w KQkq - 4 4",
                "rnbqkbnr/pppppppp/8/8/8/P6P/1PPPPPP1/RNBQKBNR b KQkq - 0 2"):
        board = chess.Board(fen)
        got = CF.choose_anchors(fen)
        assert len(got) == 4 and len(set(got)) == 4
        assert all(board.piece_at(chess.parse_square(s)) is None for s in got), (fen, got)
        files = [CF.sq_index(s)[0] for s in got]
        ranks = [CF.sq_index(s)[1] for s in got]
        assert max(files) - min(files) >= 3 and max(ranks) - min(ranks) >= 2, (fen, got)


def test_touch_fit_height_and_tilt():
    bm = make_model()
    tip = 6.0
    # the board 3 mm above the model everywhere, plus 1 mm per 100 mm along robot x
    touches = {n: bm.top_surface_z_mm + 3.0 + 0.01 * bm.square_center(n)[0] + tip for n in ANCHORS}
    rep = CF.touch_fit(bm, touches, tip)
    assert abs(rep["dz_mm"] - (3.0 + 0.01 * np.mean([bm.square_center(n)[0] for n in ANCHORS]))) < 1e-6
    assert abs(rep["tilt_mm_per_100mm"][0] - 1.0) < 1e-6


def test_wrist_metrics_scale():
    """The wrist camera seeing the board 5 % too big (the Dec 9 high look saw 7 %) must show as scale 1.05."""
    P = np.array([[x, y] for x in (-60.0, 0.0, 60.0) for y in (300.0, 360.0)])
    c = P.mean(0)
    M = c + 1.05 * (P - c) + [2.0, -1.0]
    offs = [(0, 0, float(m[0] - p[0]), float(m[1] - p[1]), [p[0] / 1000, p[1] / 1000, 0.03]) for p, m in zip(P, M)]
    w = CF.wrist_metrics(offs)
    assert w["n"] == 6 and abs(w["scale"] - 1.05) < 1e-3


@pytest.fixture
def journal(tmp_path, monkeypatch):
    monkeypatch.setattr(CAL, "CALIB_ROOT", tmp_path)
    monkeypatch.setattr(CAL, "_stdin_live", lambda: False)       # answers only through the file, as an agent gives them
    return CAL.Journal(str(tmp_path / "sess"))


def _answer_later(path, lines, delay=0.4):
    def run():
        for text in lines:
            time.sleep(delay)
            tmp = path.with_suffix(".tmp")
            tmp.write_text(text + "\n")
            tmp.replace(path)
    t = threading.Thread(target=run, daemon=True)
    t.start()
    return t


def test_stale_answer_is_refused_and_the_right_one_taken(journal, tmp_path):
    ask = CAL.Ask(journal, timeout_s=10)
    _answer_later(journal.dir / "answer", ["7 f+20", "1 f+3 r-2"])
    assert ask("TEACH a3 (high)?") == "f+3 r-2"
    kinds = [json.loads(line)["kind"] for line in (journal.dir / "events.jsonl").read_text().splitlines()]
    assert "stale_answer" in kinds and "answer" in kinds
    st = json.loads((journal.dir / "status.json").read_text())
    assert st["prompt_id"] == 1 and not st["waiting"]
    assert (tmp_path / "LATEST").read_text().strip() == str(journal.dir)


def test_unanswered_question_times_out(journal):
    ask = CAL.Ask(journal, timeout_s=1.0)
    t0 = time.time()
    assert ask("anyone?") is None
    assert time.time() - t0 < 5


def test_an_answer_left_from_the_previous_question_is_not_reused(journal):
    """The answer file is cleared when a question opens: an answer to Q1 written late cannot answer Q2."""
    ask = CAL.Ask(journal, timeout_s=10)
    _answer_later(journal.dir / "answer", ["1 yes"], delay=0.2)
    assert ask("Q1?") == "yes"
    (journal.dir / "answer").write_text("1 yes\n")                # late duplicate of Q1's answer
    _answer_later(journal.dir / "answer", ["2 no"], delay=0.6)
    assert ask("Q2?") == "no"
