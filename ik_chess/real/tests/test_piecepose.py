"""piecepose.py without the model: the physical standing / lying test, the clutter filter, the (64, 13) probabilities and
the colour swap. A synthetic overhead camera (C920-like, 60 deg above the board, like the rig's 54-61) and the measured piece sizes."""
import json
from pathlib import Path

import chess
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
from real import piecepose as PP  # noqa: E402
from board_geometry import Camera  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
PROF = json.load(open(ROOT / "calib" / "piece_profiles.json"))["measured"]
TOP = 10.0
F = PP.BoardFrame([-160.0, -160.0, TOP], [1, 0, 0], [0, 1, 0], [0, 0, 1], 40.0)   # 40 mm squares centred on (0, 0), a1 at -x -y


def camera(elev_deg=60.0, dist=450.0):
    """Looks at the board centre (0, 0, TOP) from -y, elev_deg above the board."""
    e = np.radians(elev_deg)
    c = np.array([0.0, -dist * np.cos(e), TOP + dist * np.sin(e)])
    z = np.array([0.0, 0.0, TOP]) - c
    z /= np.linalg.norm(z)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = np.stack([x, y, z], 1), c
    return Camera("overhead", [[940.0, 0, 640.0], [0, 940.0, 360.0], [0, 0, 1]], [0, 0, 0, 0, 0], T)


def sizes(t):
    p = PROF[t]
    return p["h"] * 1000.0, float(p["r"][0]), float(min(p["r"][-1], 5.0))


def standing_px(cam, xy, t):
    h, _, _ = sizes(t)
    return cam.project(np.array([[xy[0], xy[1], TOP], [xy[0], xy[1], TOP + h]]))


def lying_px(cam, xy, deg, t):
    h, r0, rt = sizes(t)
    u = np.array([np.cos(np.radians(deg)), np.sin(np.radians(deg))])
    L = np.sqrt(h ** 2 - (r0 - rt) ** 2)
    return cam.project(np.array([[xy[0], xy[1], TOP + r0], [*(np.asarray(xy) + L * u), TOP + rt]]))


@pytest.mark.parametrize("t", ["pawn", "queen", "king", "knight"])
@pytest.mark.parametrize("xy", [(0.0, 0.0), (-80.0, 60.0), (90.0, -70.0)])
def test_standing_piece_reads_standing_at_its_base(t, xy):
    cam = camera()
    b, top = standing_px(cam, xy, t)
    g = PP.pose_test(cam, F, b, top, *sizes(t))
    assert g["pose"] == "standing" and not g["unsure"]
    assert np.linalg.norm(g["xy"] - (np.asarray(xy) + 160.0)) < 0.5


AWAY = pytest.mark.xfail(strict=True, reason="known blind spot: lying straight away from the camera reads standing about 1.2x too tall "
                         "at the rig's 60 deg, inside the height check's 0.6-1.5 band (synthetic test: the check catches 35 of 58 such misreads)")


@pytest.mark.parametrize("t", ["pawn", "queen", "king"])
@pytest.mark.parametrize("deg", [0, 45, pytest.param(90, marks=AWAY), 135, 180, 270])
def test_lying_piece_reads_lying_with_its_axis(t, deg):
    cam = camera()
    b, top = lying_px(cam, (10.0, 20.0), deg, t)
    g = PP.pose_test(cam, F, b, top, *sizes(t))
    assert g["pose"] == "lying" and not g["unsure"]
    assert abs((g["axis_deg"] - deg + 180) % 360 - 180) < 2.0
    h = sizes(t)[0]
    mid = np.array([10.0, 20.0]) + 0.5 * h * np.array([np.cos(np.radians(deg)), np.sin(np.radians(deg))])
    assert np.linalg.norm(g["xy"] - (mid + 160.0)) < 3.0


def test_top_point_that_fits_no_piece_of_this_set_is_unsure():
    cam = camera()
    h = sizes("pawn")[0]
    b, _ = standing_px(cam, (0.0, 0.0), "pawn")
    far = cam.project(np.array([[0.0, 0.0, TOP + 3.0 * h]]))[0]        # three pawn heights up: no pawn, standing or lying
    assert PP.pose_test(cam, F, b, far, *sizes("pawn"))["unsure"]


def test_tilted_board_plane():
    """A board tilted 4 deg about the files: a piece standing on it (along its normal) reads standing, at its base."""
    a = np.radians(4.0)
    n, ry = np.array([0.0, -np.sin(a), np.cos(a)]), np.array([0.0, np.cos(a), np.sin(a)])
    Ft = PP.BoardFrame(np.array([-160.0, 0.0, TOP]) - 160.0 * ry, [1, 0, 0], ry, n, 40.0)
    cam = camera()
    h = sizes("queen")[0]
    for bxy in ([60.0, 40.0], [300.0, 290.0]):
        base = Ft.robot(bxy)[0]
        px = cam.project(np.array([base, base + h * n]))
        g = PP.pose_test(cam, Ft, px[0], px[1], *sizes("queen"))
        assert g["pose"] == "standing" and not g["unsure"] and np.linalg.norm(g["xy"] - bxy) < 0.5


def reader(cam):
    r = PP.PiecePoseReader.__new__(PP.PiecePoseReader)
    r.cam, r.F, r.prof, r.flip, r.thr = cam, F, PROF, False, 127.5
    r.burst, r.grab_mode = None, "burst"
    return r


def test_scene_keeps_board_pieces_and_drops_clutter_beside_the_board():
    cam = camera()
    r = reader(cam)
    kp = np.array([standing_px(cam, (-130.0, -130.0), "queen"),      # a1 square centre is (-140, -140): on the board, 10 mm off
                   lying_px(cam, (60.0, 20.0), 30, "pawn"),            # knocked over on the board
                   standing_px(cam, (200.0, 0.0), "pawn"),             # a real piece beside the board
                   standing_px(cam, (-200.0, 0.0), "pawn")])           # beside the board, weak: dropped
    far = cam.project(np.array([[0.0, 200.0, TOP + 200.0]]))[0]
    kp = np.concatenate([kp, [[cam.project(np.array([[0.0, 200.0, TOP]]))[0], far]]])   # beside the board, fits no piece: dropped
    sc = r.scene_from(kp, np.array([4, 6, 0, 0, 10]), np.array([0.9, 0.8, 0.7, 0.3, 0.9]))
    by = {(d["square"], d["type"]): d for d in sc}
    assert set(by) == {("a1", "queen"), ("f5", "pawn"), (None, "pawn")}
    q = by[("a1", "queen")]
    assert q["pose"] == "standing" and np.allclose(q["offset_mm"], [10.0, 10.0], atol=0.6)
    assert np.allclose(q["xy_mm"], [-130.0, -130.0], atol=0.6)
    assert by[("f5", "pawn")]["pose"] == "lying" and not by[("f5", "pawn")]["white"]


def test_posterior_rows_and_square_from_the_base_point():
    corners = np.array([[0, 800], [800, 800], [800, 0], [0, 0]], float)   # a1 bottom left, 100 px squares
    kp = np.array([[[150.0, 650.0], [150.0, 600.0]],                     # base on b2
                   [[160.0, 640.0], [160.0, 590.0]]])                    # a second, weaker read of it as a different class
    post = PP.posterior_from(PP_canon(), corners, kp, np.array([4, 5]), np.array([0.9, 0.3]))
    assert np.allclose(post.sum(1), 1.0)
    assert post[9].argmax() == 5 and post[9, 0] == pytest.approx(1 - min(PP.occupied(0.9), 1 - PP.EMPTY))
    assert PP.occupied(0.48) < 0.85 < PP.occupied(0.55)                  # the rig's false piece gets a wrist look, real pieces do not
    assert post[0, 0] == pytest.approx(1 - PP.EMPTY)


def PP_canon():
    PP._paths()
    import canon
    return canon


def test_colour_swap_on_a_known_position():
    r = reader(camera())
    b = chess.Board()
    seen = {n: dict(white=(n[1] in "78")) for n in ("a1", "b1", "c1", "a8", "b8", "c8")}   # every colour backwards
    r.calibrate(b, seen)
    assert r.flip and r.white(seen["a1"])


def test_live_read_keeps_what_most_frames_agree_on():
    r = reader(camera())
    r.save_dir, r.frames = None, 3
    q = dict(square="d5", type="queen", letter="Q", white=True, pose="standing")
    frames = [[dict(q, conf=0.8), dict(square="h5", type="pawn", letter="p", white=False, pose="lying", conf=0.5)],
              [dict(q, conf=0.7)],
              [dict(q, letter="K", type="king", conf=0.6)]]
    it = iter(range(3))
    r.grab = lambda: next(it)
    r.scenes = lambda ims: [frames[i] for i in ims]
    seen = r.read()
    assert set(seen) == {"d5"}                                    # h5 was in one frame of three: a hand or a flicker
    assert seen["d5"]["letter"] == "Q" and seen["d5"]["frames"] == 3 and seen["d5"]["conf"] == pytest.approx(0.7)


@pytest.mark.parametrize("mode", ["burst", "mean"])
def test_live_read_takes_a_burst_in_one_pass_or_the_old_means(mode):
    r = reader(camera())
    r.save_dir, r.frames, r.grab_mode = None, 3, mode
    calls = {"grab": 0, "burst": [], "scenes": []}

    def grab():
        calls["grab"] += 1
        return calls["grab"] - 1

    def burst(n):
        calls["burst"].append(n)
        return list(range(n))

    def scenes(ims):
        calls["scenes"].append(list(ims))
        return [[dict(square="d5", type="queen", letter="Q", white=True, pose="standing", conf=0.9)] for _ in ims]
    r.grab, r.burst, r.scenes = grab, burst, scenes
    assert set(r.read()) == {"d5"}
    if mode == "burst":                                           # 3 consecutive raw frames, one model pass, no 6-frame means
        assert calls == {"grab": 0, "burst": [3], "scenes": [[0, 1, 2]]}
    else:
        assert calls == {"grab": 3, "burst": [], "scenes": [[0, 1, 2]]}


def test_camera_burst_gives_consecutive_new_frames():
    import threading
    import time
    from real.cameras import CvCamera
    cam = CvCamera.__new__(CvCamera)
    cam._lock, cam._frame, cam._t, cam.undistort = threading.Lock(), None, 0.0, None
    stop = []

    def feed():
        k = 0
        while not stop:
            with cam._lock:
                cam._frame, cam._t = np.full((2, 2, 3), k % 256, np.uint8), time.time()
            k += 1
            time.sleep(0.003)
    th = threading.Thread(target=feed, daemon=True)
    th.start()
    try:
        fr = cam.burst(4, raw=True)
    finally:
        stop.append(1)
        th.join()
    ids = [int(f[0, 0, 0]) for f in fr]
    assert len(ids) == 4 and all(b > a for a, b in zip(ids, ids[1:]))  # each newer than the one before
