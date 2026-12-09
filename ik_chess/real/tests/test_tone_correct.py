"""Per-frame tone correction of the overhead frame (tone.py, #603): synthetic frames only (a procedural board seen by a synthetic
overhead camera; no real camera image is used anywhere). No model weights: the "reader" here is the brightness colour test
(a fixed daytime threshold on each square's patch: occupied if it differs from an empty square of its colour, white if bright).

RED: in dim, low-gamma or uneven light the empty squares miss the daytime levels and that colour test errs. GREEN: after the
correction the levels are within tolerance and the test errs less, with a hand and the arm over some reference squares, and
with a set of empty squares that is one move out of date."""
from pathlib import Path

import chess
import cv2
import numpy as np
import pytest

from real import tone as T  # noqa: E402
from real import piecepose as PP  # noqa: E402
from board_geometry import Camera  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
TOP, S = 10.0, 40.0
F = PP.BoardFrame([-160.0, -160.0, TOP], [1, 0, 0], [0, 1, 0], [0, 0, 1], S)          # 40 mm squares centred on (0, 0)
SIZE = (640, 360)
DAY_LIGHT, DAY_DARK, WHITE_PIECE, BLACK_PIECE, SKIN, ARM = 200.0, 60.0, 245.0, 20.0, 150.0, 40.0
SQUARES = [f + str(r) for f in "abcdefgh" for r in range(1, 9)]


def camera(elev_deg=60.0, dist=600.0):
    e = np.radians(elev_deg)
    c = np.array([0.0, -dist * np.cos(e), TOP + dist * np.sin(e)])
    z = np.array([0.0, 0.0, TOP]) - c
    z /= np.linalg.norm(z)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    Tm = np.eye(4)
    Tm[:3, :3], Tm[:3, 3] = np.stack([x, np.cross(z, x), z], 1), c
    return Camera("overhead", [[470.0, 0, 320.0], [0, 470.0, 180.0], [0, 0, 1]], [0, 0, 0, 0, 0], Tm)


CAM = camera()


def square_mm(sq):
    return F.centre(sq)


def world(xy_board, h=0.0):
    return F.robot(xy_board, h)


def quads():
    d = T.PATCH * S
    return {sq: CAM.project(np.stack([world(square_mm(sq) + [sx * d, sy * d])[0] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]))
            for sq in SQUARES}


def corners_px():
    return CAM.project(np.array([world([x * S, y * S])[0] for x, y in ((0, 0), (8, 0), (8, 8), (0, 8))]))


def corrector(**kw):
    return T.ToneCorrector(quads(), corners_px(), T.Settings(dark=DAY_DARK, **kw))


def albedo(pieces, hands=(), arm=None):
    """The scene at 'daytime' (what an evenly lit camera at the right exposure would give): float image 0..255 and the world xy of every pixel."""
    W, H = SIZE
    uv = np.stack(np.meshgrid(np.arange(W), np.arange(H)), -1).reshape(-1, 2).astype(float)
    d, o = CAM.rays(uv), CAM.center
    P = o + ((TOP - o[2]) / d[:, 2])[:, None] * d
    b = (P[:, :2] + 160.0) / S
    on = (b >= 0).all(1) & (b < 8).all(1)
    light = (np.floor(b[:, 0]) + np.floor(b[:, 1])) % 2 == 1
    v = np.where(on, np.where(light, DAY_LIGHT, DAY_DARK), 120.0)
    img = v.reshape(H, W).astype(np.float32)
    for sq, white in pieces.items():                       # a piece: the hull of its base ring and its top ring
        c = square_mm(sq)
        ring = lambda r, h: np.stack([world(c + r * np.array([np.cos(a), np.sin(a)]), h)[0] for a in np.linspace(0, 2 * np.pi, 12, endpoint=False)])
        pts = CAM.project(np.vstack([ring(0.36 * S, 0.0), ring(0.2 * S, 28.0)]))
        cv2.fillConvexPoly(img, cv2.convexHull(np.round(pts).astype(np.int32)), WHITE_PIECE if white else BLACK_PIECE)
    for poly in hands:                                     # board-frame polygons (mm) at hand height
        cv2.fillConvexPoly(img, np.round(CAM.project(np.stack([world(p, 15.0)[0] for p in poly]))).astype(np.int32), SKIN)
    if arm is not None:
        cv2.fillConvexPoly(img, np.round(CAM.project(np.stack([world(p, 25.0)[0] for p in arm]))).astype(np.int32), ARM)
    return img, P[:, :2].reshape(H, W, 2)


def lamp_flat(gain):
    return lambda xy: np.full(xy.shape[:2], gain)


def lamp_vignette(gain, fall=0.4):
    return lambda xy: gain * (1.0 - fall * (np.hypot(xy[..., 0], xy[..., 1]) / 226.0) ** 2)


def lamp_corner(gain, floor=0.25, sigma=1.1):
    """One lamp over the h8 corner: a Gaussian pool of light, sigma in board half-widths."""
    return lambda xy: gain * (floor + (1 - floor) * np.exp(-((xy[..., 0] - 160.0) ** 2 + (xy[..., 1] - 160.0) ** 2) / (2 * (sigma * 160.0) ** 2)))


def expose(img, xy, lamp, gamma_e, noise=2.5, seed=0):
    """What the camera records: gain(x, y) * scene, then the camera's gamma, noise, 8 bit, three equal channels (white-balanced)."""
    v = np.clip(lamp(xy) * img / 255.0, 0, 1) ** gamma_e * 255.0
    v = v + np.random.default_rng(seed).normal(0, noise, v.shape)
    g = np.clip(v, 0, 255).round().astype(np.uint8)
    return np.repeat(g[..., None], 3, 2)


LIGHTING = {
    "dim": (lamp_flat(0.45), 1.0),
    "low_gamma": (lamp_flat(0.9), 1.8),
    "dim_and_gamma": (lamp_flat(0.5), 1.4),
    "vignette": (lamp_vignette(0.85), 1.2),
    "one_corner_lamp": (lamp_corner(0.9), 1.2),
}
START = chess.Board()
MID = chess.Board("r1bqkbnr/1ppp1ppp/p1n5/1B2p3/4P3/5N2/PPPP1PPP/RNBQK2R w KQkq - 0 4")
HAND = [(2.2 * S, 2.1 * S), (5.0 * S, 2.1 * S), (5.0 * S, 3.4 * S), (2.2 * S, 3.4 * S)]        # over c3-e4's neighbourhood: light and dark empty squares
ARM_BAR = [(5.1 * S, 2.1 * S), (5.9 * S, 2.1 * S), (5.9 * S, 5.9 * S), (5.1 * S, 5.9 * S)]       # down the f file


def covered(polys):
    """Squares whose reference patch a hand or the arm covers (their truth is a hand, not a piece or an empty square)."""
    out = set()
    q = quads()
    for sq in SQUARES:
        c = q[sq].mean(0)
        for poly in polys:
            pp = np.round(CAM.project(np.stack([world(p, 20.0)[0] for p in poly]))).astype(np.int32)
            if cv2.pointPolygonTest(pp, (float(c[0]), float(c[1])), False) >= 0:
                out.add(sq)
    return out


def frame(board, lighting, hands=(), arm=None, seed=0):
    lamp, gamma_e = LIGHTING[lighting]
    pieces = {chess.square_name(s): p.color for s, p in board.piece_map().items()}
    img, xy = albedo(pieces, hands, arm)
    return expose(img, xy, lamp, gamma_e, seed=seed), pieces


def empties(board):
    return {chess.square_name(s) for s in chess.SQUARES if board.piece_at(s) is None}


def patch_median(g, sq):
    """The median grey of a square's patch (own sampling, independent of tone.py)."""
    m = np.zeros(g.shape[:2], np.uint8)
    cv2.fillPoly(m, [np.round(quads()[sq]).astype(np.int32)], 1)
    return float(np.median(g[m.astype(bool)][:, 0]))


def colour_test(g, skip=()):
    """The fixed daytime brightness test: {square: None (empty) | 'w' | 'b'}."""
    out = {}
    for sq in SQUARES:
        if sq in skip:
            continue
        lv = patch_median(g, sq)
        base = DAY_LIGHT if T.is_light(sq) else DAY_DARK
        out[sq] = None if abs(lv - base) <= 30 else ("w" if lv > 128 else "b")
    return out


def accuracy(g, pieces, skip=()):
    got = colour_test(g, skip)
    truth = {sq: (None if sq not in pieces else ("w" if pieces[sq] else "b")) for sq in got}
    return float(np.mean([got[s] == truth[s] for s in got]))


def level_error(g, board, skip=()):
    """(median error of the empty light squares from 200, of the empty dark squares from DAY_DARK), over squares not covered."""
    e = [sq for sq in empties(board) if sq not in skip]
    L = [patch_median(g, sq) - DAY_LIGHT for sq in e if T.is_light(sq)]
    D = [patch_median(g, sq) - DAY_DARK for sq in e if not T.is_light(sq)]
    return float(np.median(L)), float(np.median(D)), float(np.max(np.abs(L))), float(np.max(np.abs(D)))


@pytest.fixture(scope="module")
def tc():
    return corrector()


def test_synthetic_daytime_frame_reads_right():
    """The harness itself: at daytime exposure the colour test is right on the start position (else the RED/GREEN below mean nothing)."""
    g, pieces = frame(START, "dim")
    img, xy = albedo(pieces)
    day = expose(img, xy, lamp_flat(1.0), 1.0)
    assert accuracy(day, pieces) >= 0.97
    assert abs(level_error(day, START)[0]) < 4 and abs(level_error(day, START)[1]) < 4


@pytest.mark.parametrize("lighting", LIGHTING)
@pytest.mark.parametrize("board", [START, MID], ids=["start", "midgame"])
def test_uncorrected_frames_miss_the_daytime_levels_and_the_colour_test_errs(lighting, board):
    g, pieces = frame(board, lighting)
    light_err, dark_err, light_max, dark_max = level_error(g, board)
    assert max(abs(light_err), light_max / 2) > 15 or dark_max > 20, (lighting, light_err, dark_err)
    assert accuracy(g, pieces) < 0.85


@pytest.mark.parametrize("lighting", LIGHTING)
@pytest.mark.parametrize("board", [START, MID], ids=["start", "midgame"])
def test_corrected_frames_hit_the_daytime_levels_and_the_colour_test_improves(tc, lighting, board):
    g, pieces = frame(board, lighting)
    out = tc(g, empties(board))
    assert tc.last["applied"], tc.last
    light_err, dark_err, light_max, dark_max = level_error(out, board)
    assert abs(light_err) <= 6 and abs(dark_err) <= 8, (lighting, light_err, dark_err, tc.last["deg"], tc.last["gamma"])
    assert light_max <= 25 and dark_max <= 25, (lighting, light_max, dark_max)           # every empty square, not only the median
    assert accuracy(out, pieces) >= 0.97, accuracy(out, pieces)
    assert accuracy(out, pieces) > accuracy(g, pieces) + 0.15


@pytest.mark.parametrize("lighting", ["dim_and_gamma", "one_corner_lamp"])
def test_a_hand_and_the_arm_over_reference_squares_do_not_break_the_fit(tc, lighting):
    """A hand over c3..e4 and the arm down the f file cover light and dark squares the game believes empty (they are in the
    reference set): the robust fit must still land the rest."""
    g, pieces = frame(START, lighting, hands=[HAND], arm=ARM_BAR)
    skip = covered([HAND, ARM_BAR])
    assert len(skip & empties(START)) >= 6                                    # the test really covers reference squares
    out = tc(g, empties(START))
    assert tc.last["applied"]
    light_err, dark_err, light_max, dark_max = level_error(out, START, skip)
    assert abs(light_err) <= 6 and abs(dark_err) <= 8 and light_max <= 25, (lighting, light_err, dark_err, light_max)
    assert accuracy(out, pieces, skip) >= 0.97


def test_a_set_of_empty_squares_one_move_out_of_date_is_fine(tc):
    """While the human's move is read the game still thinks e2 holds a pawn and e4 is empty: the pawn stands on e4."""
    after = START.copy()
    after.push_san("e4")
    g, pieces = frame(after, "dim_and_gamma")
    out = tc(g, empties(START))                                               # the position BEFORE the move
    assert tc.last["applied"]
    assert abs(level_error(out, after)[0]) <= 6 and accuracy(out, pieces) >= 0.97


def test_a_daytime_frame_is_left_alone(tc):
    img, xy = albedo({chess.square_name(s): p.color for s, p in START.piece_map().items()})
    day = expose(img, xy, lamp_flat(1.0), 1.0)
    out = tc(day, empties(START))
    assert np.abs(out.astype(int) - day.astype(int)).mean() < 3.0
    assert abs(tc.last["gamma"] - 1.0) < 0.15


def test_unknown_empties_or_too_few_references_return_the_frame_unchanged(tc):
    g, _ = frame(START, "dim")
    assert tc(g, None) is g and not tc.last["applied"]
    few = ["a3", "b3", "c3"]                                                  # one or two light squares
    assert tc(g, few) is g and "usable empty light squares" in tc.last["reason"]


def test_clipped_squares_are_not_references(tc):
    """A frame whose light squares are blown out to 255 cannot be corrected: identity, with the reason."""
    g = np.full((SIZE[1], SIZE[0], 3), 255, np.uint8)
    assert tc(g, empties(START)) is g and not tc.last["applied"]


def test_noise_free_flat_dim_frame_is_exact(tc):
    img, xy = albedo({})
    g = expose(img, xy, lamp_flat(0.5), 1.4, noise=0.0)
    out = tc(g, set(SQUARES))
    assert abs(level_error(out, chess.Board(None))[0]) <= 2 and abs(level_error(out, chess.Board(None))[1]) <= 3


def test_the_correction_is_deterministic():
    g, _ = frame(START, "vignette")
    a, b = corrector()(g, empties(START)), corrector()(g, empties(START))
    assert np.array_equal(a, b)


# -- the readers and the config --

class StubModel:
    """Stands in for PiecePose: records the frames the reader gives the model."""

    def __init__(self):
        self.seen = []

    def warmup(self, *a, **k):
        pass

    def detect_many(self, bgrs, corners, f):
        self.seen += list(bgrs)
        return [(np.zeros((0, 2, 2)), np.zeros(0, int), np.zeros(0)) for _ in bgrs]

    def detect(self, bgr, corners, f):
        return self.detect_many([bgr], corners, f)[0]


def long_cfg(tone):
    from real.config import Config
    cfg = Config.load(ROOT / "calib" / "ik_real_long.json")
    for k in ("board_model", "extrinsics_overhead"):
        setattr(cfg, k, str(ROOT / getattr(cfg, k)))
    cfg.setup = {**cfg.setup}
    if tone is None:
        cfg.setup.pop("tone_correct", None)
    else:
        cfg.setup["tone_correct"] = tone
    cfg.recogniser = {**cfg.recogniser, "warmup": False}
    return cfg


def long_frame(cfg):
    """A dim, uneven procedural frame with the LONG rig's calibrated overhead camera (numbers from calib/, no photograph)."""
    from board_geometry import load_board_model
    bm = load_board_model(cfg.board_model)
    Fb, cam = PP.BoardFrame.from_model(bm), PP._overhead(cfg)
    W, H = 1280, 720
    uv = np.stack(np.meshgrid(np.arange(W), np.arange(H)), -1).reshape(-1, 2).astype(float)
    xy = Fb.hit(cam, uv, 0.0)
    on = (xy >= 0).all(1) & (xy < 8 * Fb.S).all(1)
    light = (np.floor(xy[:, 0] / Fb.S) + np.floor(xy[:, 1] / Fb.S)) % 2 == 1
    v = np.where(on, np.where(light, DAY_LIGHT, DAY_DARK), 120.0).reshape(H, W)
    gain = (0.3 + 0.5 * np.exp(-((xy[:, 0] - 8 * Fb.S) ** 2 + xy[:, 1] ** 2) / (2 * (4 * Fb.S) ** 2))).reshape(H, W)
    g = np.clip(gain * v / 255.0, 0, 1) ** 1.3 * 255.0 + np.random.default_rng(1).normal(0, 2.0, (H, W))
    return np.repeat(np.clip(g, 0, 255).round().astype(np.uint8)[..., None], 3, 2), cam, Fb


def test_the_config_loads_with_the_key_absent_present_or_off():
    from real.config import Config
    base = Config.load(ROOT / "calib" / "ik_real_long.json")
    assert T.settings(base.setup.get("tone_correct")) is None                # OFF in the shipped config
    assert T.settings(True) == T.Settings() and T.settings(False) is None and T.settings(None) is None
    s = T.settings({"dark": 55, "min_light": 6})
    assert s.dark == 55 and s.min_light == 6 and s.light == T.LIGHT
    assert T.settings({"enabled": False, "dark": 55}) is None


def test_piecepose_reader_gets_raw_frames_when_off_and_corrected_frames_when_on():
    cfg = long_cfg(None)
    g, cam, Fb = long_frame(cfg)
    off, on = StubModel(), StubModel()
    r0 = PP.PiecePoseReader(cfg, grab=None, pp=off)
    assert r0.tone is None
    r0.read(g)
    assert np.array_equal(off.seen[0], g)                                    # untouched
    cfg2 = long_cfg(True)
    r1 = PP.PiecePoseReader(cfg2, grab=None, pp=on)
    r1.expect(START)
    r1.read(g)
    assert not np.array_equal(on.seen[0], g)
    # the light squares' level the model now sees is the daytime level; before, it was far off
    tcl = r1.tone
    lt = [q for q in ("a4", "b3", "c4", "d3", "e4", "f3", "g4", "h3") if q in tcl.quads]
    assert abs(np.median([v[0] for v in tcl.levels(on.seen[0], lt).values()]) - T.LIGHT) < 12
    assert abs(np.median([v[0] for v in tcl.levels(g, lt).values()]) - T.LIGHT) > 30


def test_the_reader_without_a_position_does_not_touch_the_frame():
    """tone_correct on, but the game has not told the reader any position yet (expect() never called): identity, not a guess."""
    cfg = long_cfg(True)
    g, _, _ = long_frame(cfg)
    m = StubModel()
    r = PP.PiecePoseReader(cfg, grab=None, pp=m)
    r.read(g)
    assert np.array_equal(m.seen[0], g)
