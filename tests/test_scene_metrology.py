"""On-scene metrology (#90): fast geometric tests without MuJoCo. A lathe piece is rasterised in two synthetic cameras and measured back.
Each test pins one way the measurement can silently go wrong (cap bias of the naive top, fixed-height nodes, thin cross, wall edge, advice sign)."""
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

R = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(R / "src" / "robot")]
from board_geometry import Camera  # noqa: E402
from scene_metrology import pieces as PC, profile as PR  # noqa: E402
from scene_metrology.lathe import FastCam, draw_head, draw_piece  # noqa: E402


def lookat(eye, look, f=900.0, W=1280, H=720):
    eye, look = np.array(eye, float), np.array(look, float)
    z = look - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = np.stack([x, y, z], 1), eye
    return FastCam(Camera("c", [[f, 0, W / 2 - .5], [0, f, H / 2 - .5], [0, 0, 1]], np.zeros(5), T), (W, H))


CAM_O = lookat([100, -40, 330], [0, 262, 0])
CAM_D = lookat([350, 160, 170], [0, 262, 0])


def piece_mask(cam, zs, rs, c=(0, 262)):
    cv = np.zeros((720, 1280), np.uint8)
    draw_piece(cv, cam, c[0], c[1], 0.0, zs, rs)
    return cv


def test_axis_top_has_cap_bias_and_two_view_removes_it():
    """A flat-topped piece (cap radius 8 mm): method A over-reads the height by r_cap*tan(elevation); method B (two elevations) recovers it."""
    zs = [0, 20, 60, 61]
    rs = [10, 6, 8, 8]
    hA = []
    el = []
    for cam in (CAM_O, CAM_D):
        m = (piece_mask(cam, zs, rs) > 127).astype(np.float32)
        hA.append(PC.axis_top_height(m, cam, (0, 262), 0.0))
        el.append(cam.elevation_deg(np.array([0, 262, 30.0])))
    assert all(h > 61.5 for h in hA), hA                    # biased high in both views
    h, rc = PC.two_view_height(hA[0], el[0], hA[1], el[1])
    assert abs(h - 61) < 2.5 and 4 < rc < 12


def test_profile_zr_height_is_decoupled_from_nodes():
    """The top moves without moving the nodes below it (the failure of height-normalised nodes: a taller pawn shifted every radius)."""
    r = np.linspace(12, 4, PC.NODES)
    z1, r1 = PC.profile_zr(50.0, r)
    z2, r2 = PC.profile_zr(56.0, r)
    assert np.allclose(z1[:-1], z2[:len(z1) - 1]) and np.allclose(r1[:-1], r2[:len(z1) - 1])
    assert z1[-1] == 50.0 and z2[-1] == 56.0


def test_fan_rays_see_a_thin_cross():
    """A king's cross (3 mm radius spike on a 9 mm crown) is only caught reliably by the fan of rays along the vertical axis: with the piece
    off the image centre the axis is tilted in the image and no uniform ray runs along it."""
    zs = [0, 10, 40, 60, 62, 78, 95]
    rs = [20, 12, 8, 11, 3, 3, 0.5]
    c = (-90.0, 262.0)
    m = cv2.GaussianBlur(piece_mask(CAM_D, zs, rs, c).astype(np.float32), (0, 0), 0.5)
    org, _ = CAM_D.project(np.array([[c[0], c[1], PC.Z_ORIGIN]]))
    dirs = PC.piece_dirs(CAM_D, c, 0.0)
    up = dirs[-9]
    near_up = lambda d: d @ up > np.cos(np.deg2rad(4.0))
    e_uni = PC.ray_extents(m, org[0])
    e_fan = PC.ray_extents(m, org[0], dirs)
    assert e_fan[near_up(dirs)].max() > e_uni[near_up(PC._DIR)].max() + 4


def test_sdt_is_signed_and_subpixel_continuous():
    cv = np.zeros((60, 60), np.uint8)
    cv[:, :30] = 255
    cv[:, 30] = 100                                           # 39 % covered column: boundary at x = 29.5 + 0.39
    s = PC.sdt(cv)
    assert s[30, 10] < 0 < s[30, 50] and abs(s[30, 30] - (0.5 - 100 / 255)) < 1e-6


def test_knight_head_box_is_one_sided():
    cv = np.zeros((720, 1280), np.uint8)
    draw_head(cv, CAM_O, 0, 262, 0.0, 0.0, 20.0, 5.0, 20.0, 40.0)
    ys, xs = np.nonzero(cv > 127)
    p0, _ = CAM_O.project(np.array([[0.0, 262.0, 30.0]]))
    assert xs.max() > p0[0, 0] + 10 and xs.min() > p0[0, 0] - 9        # extends only toward +x of the board frame in this view


def test_to_piece_set_slices_and_inflation():
    prof = {"pieces": {L: dict(height=0.06, height_sigma=0.001, profile=[[0.005 * (i + .5), 0.012 - 0.0002 * i] for i in range(12)], profile_dz=0.005,
                                r_sigma=[0.001] * 12) for L in "KQRBNP"}}
    ps, kh = PR.to_piece_set(prof)
    assert kh == 0.06 and len(ps["king"]["r"]) == 12 and abs(ps["king"]["r"][0] - 11.9) < 0.2
    q = PR.inflate(prof, 2.0)
    assert abs(q["pieces"]["K"]["height"] - 0.062) < 1e-9 and abs(q["pieces"]["K"]["profile"][0][1] - (0.012 + 0.002)) < 1e-9


class _BM:
    def __init__(self, ymin, border=25.0, sq=55.0, x=0.0):
        self.square_mm, self.border_mm, self.yaw_deg, self.center_mm = sq, border, 0.0, [x, ymin + 4 * sq, 20.0]
        self.corners_mm = {"a1": [x + 4 * sq, ymin, 20.0], "h1": [x - 4 * sq, ymin, 20.0], "h8": [x - 4 * sq, ymin + 8 * sq, 20.0], "a8": [x + 4 * sq, ymin + 8 * sq, 20.0]}


@pytest.mark.parametrize("ymin,expect_move,inside", [(38.8 + 100.0 + 10, 0.0, True), (38.8 + 60.0, -40.0, False), (38.8 + 300.0, None, False), (38.8 + 97.0, 0.0, True)])
def test_placement_advice_sign(ymin, expect_move, inside):
    a = PR.placement_advice(_BM(ymin, border=25.0))
    assert a["in_reach_window"] == inside
    if expect_move is not None:
        assert abs(a["move_toward_robot_mm"] - expect_move) < 1.0
    else:
        assert a["move_toward_robot_mm"] > 0                    # too far: move TOWARD the robot (positive)


def test_unknown_border_is_assumed_wide():
    a = PR.placement_advice(_BM(38.8 + 120.0, border=None))
    assert a["border_assumed"] is True


def test_king_floor_lifts_a_truncated_king_only():
    mk = lambda h: dict(height=h, height_sigma=0.001, profile=[[0.005 * (i + .5), 0.01] for i in range(int(h / 0.005))], profile_dz=0.005, r_sigma=[0.001] * int(h / 0.005))
    prof = {"pieces": {"K": mk(0.070), "Q": mk(0.085)}}
    q = PR.king_floor(prof)
    assert abs(q["pieces"]["K"]["height"] - 0.092) < 1e-9 and q["pieces"]["K"]["profile"][-1][0] > 0.085
    prof2 = {"pieces": {"K": mk(0.095), "Q": mk(0.085)}}
    assert PR.king_floor(prof2)["pieces"]["K"]["height"] == 0.095


def test_jaw_opening_clears_the_crown_at_its_upper_bound():
    z = [0.0, 0.01, 0.02, 0.03, 0.04, 0.05]
    r = [0.012, 0.010, 0.009, 0.008, 0.013, 0.006]              # a crown at 40 mm wider than the grip slice
    prof = dict(pieces={"Q": dict(profile=[[a, b] for a, b in zip(z, r)], r_sigma=[0.001] * 6, height=0.05, height_sigma=0.002)})
    j = PR.jaw_opening(prof, "Q", 0.02, k=2.0, margin_mm=1.5)
    assert j["closure_radius_m"] == pytest.approx(0.009)
    assert j["descent_radius_upper_m"] == pytest.approx(0.013 + 0.002)
    assert j["gap_open_m"] == pytest.approx(2 * (0.015 + 0.0015))
    assert j["limiting_height_m"] == pytest.approx(0.04)
    assert j["gap_open_m"] > 2 * (j["closure_radius_m"] + 0.002)       # what a grip-height-only opening would give


def test_board_consistency_flags_a_consistent_wrong_wall_and_keeps_good_ones():
    from scene_metrology.board import board_consistency
    # old-scenery black vinyl board on a black frame: wall reads 17.3 mm for a true 10 mm, 0.1 mm spread, no dark strip; the frame edge says border 13.2, the wall base 30.8
    th = dict(thickness_mm=17.3, strip_frac=0.0, per_view={"diag": dict(median=17.25, n=4), "overhead": dict(median=18.4, n=4)})
    bad = board_consistency(th, 11.6, 11.7, 30.8, 13.2)
    assert bad["status"] == "board_geometry_uncertain" and bad["fallback"]["thickness_mm"] is None and bad["fallback"]["top_z_mm"] == pytest.approx(11.6) and bad["fallback"]["z_range_mm"] == pytest.approx([11.6, 17.3])
    # a good scene: dark strip, wall and frame agree, corner fit within 3 mm
    ok = board_consistency(dict(thickness_mm=20.1, strip_frac=1.0, per_view={"diag": dict(median=20.2, n=4), "overhead": dict(median=19.9, n=4)}), 16.7, 20.1, 25.6, 24.6)
    assert ok["status"] == "ok"
    # frame with printed coordinates (frame edge 20 mm off) but the specific wall cue and the corner fit back the wall: stays ok
    assert board_consistency(dict(thickness_mm=20.1, strip_frac=1.0), 21.9, 20.1, 25.3, 5.2)["status"] == "ok"
    # the piece bases disagree with the used height by > 4 mm: hard flag
    assert board_consistency(dict(thickness_mm=20.0, strip_frac=1.0), 20.5, 20.0, 25.0, 25.0, plane_from_bases=14.0)["status"] == "board_geometry_uncertain"
