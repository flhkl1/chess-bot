import numpy as np
import pytest

from real import boardlayout as BL

SQ = [f + str(r) for f in "abcdefgh" for r in range(1, 9)]


def make_model(color="black", cx=3.0, cy=190.0, yaw_files=180.0, sq=30.9, z=12.0):
    """Synthetic board_model dict. yaw_files = direction of the files axis (a->h), degrees."""
    from board_geometry import BoardModel
    f = np.array([np.cos(np.radians(yaw_files)), np.sin(np.radians(yaw_files)), 0.0])
    r = np.array([-f[1], f[0], 0.0]) * -1          # rotated -90: ranks_dir = (f_y, -f_x)... fixed below
    r = np.array([-f[1], f[0], 0.0])               # CCW 90 of files
    if color == "black":                            # rank 8 near the arm: ranks run away from the arm in -> use sign
        pass
    c = np.array([cx, cy, z])
    a1 = c - 4 * sq * f - 4 * sq * r
    corners = {"a1": a1, "h1": a1 + 8 * sq * f, "h8": a1 + 8 * sq * (f + r), "a8": a1 + 8 * sq * r}
    return BoardModel(corners_mm={k: v.tolist() for k, v in corners.items()}, corner_sigma_mm={}, square_mm=sq,
                      top_surface_z_mm=z, normal=[0, 0, 1], yaw_deg=yaw_files, center_mm=c.tolist(),
                      files_dir=f.tolist(), ranks_dir=r.tolist(), views_used=[], reproj_rms_px={}, method="t")


@pytest.mark.parametrize("color,yaw", [("black", 180.0), ("black", 175.0), ("black", 190.0), ("white", 0.0), ("white", 7.0)])
def test_layout_matches_board_model_all_squares(color, yaw):
    bm = make_model(yaw_files=yaw)
    L = BL.layout_from_board_model(bm, color)
    for s in SQ:
        assert np.allclose(L.square_xy(s) * 1000, bm.square_center(s)[:2], atol=0.1), (s, color, yaw)
        assert L.square_of_xy(L.square_xy(s)) == s
    assert abs(L.board_top - 0.012) < 1e-9


def test_wrong_colour_raises():
    bm = make_model(yaw_files=180.0)             # rank 8 nearer to the arm (black seat)
    BL.check_orientation(bm, "black")
    with pytest.raises(ValueError, match="rank 8 nearer|rank 1 nearer"):
        BL.check_orientation(bm, "white")


def test_mirrored_model_raises():
    bm = make_model(yaw_files=180.0)
    bm.ranks_dir = (-np.array(bm.ranks_dir)).tolist()
    with pytest.raises(ValueError, match="mirrored"):
        BL.check_orientation(bm, "black")


def test_touch_refinement_recovers_shift_yaw_height():
    bm = make_model(yaw_files=180.0)
    th, shift, dz = np.radians(1.5), np.array([2.0, -3.0]), 1.2
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    true = {n: np.array([*(R @ np.array(bm.corners_mm[n][:2]) + shift), bm.top_surface_z_mm + dz + 1.5]) for n in ("a1", "h8", "h1")}
    new, rep = BL.refine_board_model(bm, true, hover_mm=1.5)
    assert rep["ok"] and max(rep["residuals_mm"].values()) < 1e-6
    assert abs(rep["yaw_deg"] - 1.5) < 1e-6 and abs(rep["dz_mm"] - dz) < 1e-6
    for s in SQ:
        want = R @ bm.square_center(s)[:2] + shift
        assert np.allclose(new.square_center(s)[:2], want, atol=1e-6)
    assert abs(new.top_surface_z_mm - (bm.top_surface_z_mm + dz)) < 1e-9


def test_touch_noise_flags_bad_touch():
    bm = make_model()
    t = {n: np.array([*bm.corners_mm[n][:2], bm.top_surface_z_mm + 1.0]) for n in ("a1", "h8", "h1")}
    t["h1"] = t["h1"] + np.array([8.0, 0, 0])
    _, rep = BL.refine_board_model(bm, t, hover_mm=1.0)
    assert not rep["ok"]
    with pytest.raises(ValueError):
        BL.refine_board_model(bm, {"a1": t["a1"]})
