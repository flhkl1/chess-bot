"""Table localiser (docs/SIMUL_CHARUCO.md): marker layout, platform pose from rendered platform cameras, the mapping
bundle adjustment, tape scale check. Ground truth = the map used to render; the localiser sees only the images."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "robot"))
from charuco_localizer import (Cam, CharucoTableLocalizer as TableLocalizer, Shot, TileMap, build_map, ct, default_rig,  # noqa: E402
                             detect_corners, inv, look_at, rz, scale_check, se3, tile_T)
from sim_table_render import render
from table_localizer import LocalizationError  # noqa: E402

NOM = TileMap.nominal()


def plat(x, y=ct.RAIL_Y, yaw=0.0):
    return se3(rz(yaw), [x, y, 0.0])


def perturbed(seed, sd_mm=4.0, sd_deg=0.7):
    rng = np.random.default_rng(seed)
    return TileMap({k: tile_T(T[0, 3] + rng.normal(0, sd_mm), T[1, 3] + rng.normal(0, sd_mm), 0.0,
                              rng.normal(0, math.radians(sd_deg))) for k, T in NOM.tiles.items()}, NOM.boards)


def frames(true, rig, T_table_plat, **kw):
    return {cn: render(true, c, T_table_plat @ c.T_plat_cam, **kw) for cn, c in rig.items()}


def test_ids_unique_and_tiles_complete():
    ids = [i for p in ct.panels() for t in p["tiles"] for i in t["ids"]]
    assert len(ids) == len(set(ids)) == 144 and max(ids) < 250
    assert len(NOM.tiles) == 12   # 3 gap panels x 2 rows x 2 tiles; side-table tiles are placed on site


def test_tiles_detect_with_all_corners_in_the_printed_layout():
    assert ct.verify.__doc__ and ct.verify("/nonexistent-unused") == 0


def test_platform_pose_exact_map_is_sub_half_mm_at_several_stops():
    rig, loc = default_rig(), TableLocalizer(NOM, default_rig())
    for x, yaw in ((310.0, 0.0), (1219.2, 0.004), (2150.0, -0.004)):
        pp = loc.platform_pose(frames(NOM, rig, plat(x, ct.RAIL_Y + 1.0, yaw), seed=3))
        px, py, pyaw, cov = pp.x_mm, pp.y_mm, pp.yaw_rad, pp.cov
        assert abs(px - x) < 0.5 and abs(py - ct.RAIL_Y - 1.0) < 0.5 and abs(pyaw - yaw) < 1e-3, (x, px, py, pyaw)
        assert cov.shape == (3, 3) and np.all(np.diag(cov) > 0)


def test_blind_or_occluded_cameras():
    rig, loc = default_rig(), TableLocalizer(NOM, default_rig())
    fr = frames(NOM, rig, plat(900.0), seed=4)
    fr["N0"] = np.zeros_like(fr["N0"])                       # one camera dead
    pp = loc.platform_pose(fr); px, py = pp.x_mm, pp.y_mm
    assert abs(px - 900) < 0.7 and abs(py - ct.RAIL_Y) < 0.7
    blank = {cn: np.full_like(f, 150) for cn, f in fr.items()}
    with pytest.raises(LocalizationError):
        loc.platform_pose(blank)


def test_mapping_recovers_a_hand_glued_table_and_beats_the_nominal_map():
    true, rig = perturbed(1), default_rig()
    rng = np.random.default_rng(5)
    shots = []
    for x in np.linspace(300, 2150, 10):
        T = plat(x, ct.RAIL_Y + rng.normal(0, 1.5), rng.normal(0, 0.007))
        shots.append(Shot(rig, {cn: detect_corners(f, rig[cn]) for cn, f in frames(true, rig, T, seed=int(x)).items()}))
    f = 960 / math.tan(math.radians(45)); K = np.array([[f, 0, 960], [0, f, 540], [0, 0, 1.0]]); ov = {"o": Cam(K, np.eye(4))}
    for x in (500, 900, 1219, 1550, 1950, 700, 1700):         # hand-held views from 1.1 m: they tie the two rows and the ends together
        Tc = look_at([x, ct.RAIL_Y, 1100], [x, ct.RAIL_Y, 0], up=(0, 1, 0))
        shots.append(Shot(ov, {"o": detect_corners(render(true, ov["o"], Tc, seed=x), ov["o"])}))
    tm, rep = build_map(shots, NOM)
    assert rep["rms_px"] < 0.5 and rep["n_tiles"] == 12
    ts = list(true.tiles)
    A = np.array([true.tiles[t][:2, 3] for t in ts]); B = np.array([tm.tiles[t][:2, 3] for t in ts])
    ca, cb = A.mean(0), B.mean(0); U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb)); R = Vt.T @ U.T
    err = np.linalg.norm((A - ca) @ R.T + cb - B, axis=1)    # after the free rigid gauge (table frame := reference tile)
    assert err.max() < 1.5 and err.mean() < 1.0, err
    Gt = np.eye(4); Gt[:2, :2] = R; Gt[:2, 3] = cb - R @ ca
    loc, loc0 = TableLocalizer(tm, rig), TableLocalizer(NOM, rig)
    e_map, e_nom = [], []
    for x in (400.0, 1219.2, 2100.0):
        T = plat(x, ct.RAIL_Y + 1.0, 0.003); fr = frames(true, rig, T, seed=9)
        Tg = Gt @ T
        for loc_, store in ((loc, e_map), (loc0, e_nom)):
            pp = loc_.platform_pose(fr); px, py = pp.x_mm, pp.y_mm
            store.append(math.hypot(px - Tg[0, 3], py - Tg[1, 3]))
    assert max(e_map) < 1.5, e_map
    assert np.mean(e_map) < np.mean(e_nom), (e_map, e_nom)    # mapping must help over trusting the glue


def test_scale_check_flags_a_misprinted_scale():
    tm = TileMap({"N1a": NOM.tiles["N1a"], "N3b": NOM.tiles["N3b"]})
    d = float(np.linalg.norm(tm.corner_world("N1a", 0) - tm.corner_world("N3b", 9)))
    rows, mean = scale_check(tm, [("N1a", 0, "N3b", 9, d), ("N1a", 0, "N3b", 9, d * 1.004)])
    assert abs(rows[0][2] - 1) < 1e-9 and abs(mean - 1.002) < 1e-9


def wrist_cam(w=1280, h=720, hfov=80.0):
    f = (w / 2) / math.tan(math.radians(hfov / 2))
    return Cam(np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]]), np.eye(4)), (w, h)


@pytest.mark.parametrize("name,eye,target", [
    ("over gap N2", (1219.0, 900.0, 320.0), (1219.0, 960.0, 0.0)),
    ("over side table, slot field", (2800.0, 640.0, 300.0), (2790.0, 700.0, 0.0)),
    ("side table, tilted", (2760.0, 520.0, 260.0), (2830.0, 640.0, 0.0)),
])
def test_wrist_pose_over_table_and_side_table_tiles(name, eye, target):
    tm = NOM.with_side_table(2800.0, 610.0, spacing_mm=300.0)
    cam, size = wrist_cam()
    T = look_at(eye, target, up=(0, 1, 0.0) if abs(eye[0] - target[0]) + abs(eye[1] - target[1]) < 1 else (0, 0, 1.0))
    img = render(tm, cam, T, size=size, seed=2)
    Tw, cov = TableLocalizer(tm, {}).wrist_pose(img, cam)
    dt = np.linalg.norm(Tw[:3, 3] - T[:3, 3])
    ang = math.degrees(math.acos(np.clip((np.trace(Tw[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1)))
    assert dt < 1.0 and ang < 0.3, (name, dt, ang)
    # the same with an FK-style prior 20 mm / 3 degrees off
    Tp = T.copy(); Tp[:3, 3] += 20; Tp[:3, :3] = rz(math.radians(3)) @ Tp[:3, :3]
    Tw2, _ = TableLocalizer(tm, {}).wrist_pose(img, cam, prior=Tp)
    assert np.linalg.norm(Tw2[:3, 3] - T[:3, 3]) < 1.0


def test_wrist_sees_nothing_over_bare_table():
    cam, size = wrist_cam()
    img = render(NOM, cam, look_at((1219.0, 640.0, 300.0), (1219.0, 640.0, 0.0), up=(0, 1, 0)), size=size)
    with pytest.raises(LocalizationError):
        TableLocalizer(NOM, {}).wrist_pose(img, cam)
