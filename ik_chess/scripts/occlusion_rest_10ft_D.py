"""Board reading with the arm PARKED at the stock SO-101 rest (arm.HOME_Q, pan about 0; the user's rule: never move the park pose to dodge cameras) on layout_10ft_D.json.
For each board: at its station, and at every slide station used for squares that have no grasp IK at the station, the carriage is there with the arm at rest, and for each of the row's two cameras
(option C's positions, 81 deg ASSUMED, same pinhole model as check_layout_10ft_D_cameras.py) a square / piece top (+37 mm) counts as VISIBLE when it is inside the frame AND the ray to it does not
hit the arm or a carriage body first. Reports per board, per position, per camera: visible squares and piece tops, and every square / piece top hidden from BOTH cameras. When something is hidden
from both, it also scans candidate camera positions on the mast head (x -380..-170, |y| 10..90, z 700, same aim rule) and lists the ones that see every hidden square (geometry only).

    python occlusion_rest_10ft_D.py LAYOUT.json OUT.jsonl --boards 0,1"""
import argparse
import importlib.util
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
import mujoco  # noqa: E402
import occlusion_10ft_D as oc  # noqa: E402
import rail_bwood  # noqa: E402
import simul_layout_10ft as sl  # noqa: E402
from ik_chess import arm as armmod  # noqa: E402
from ik_chess import scene  # noqa: E402
from ik_chess.arm import Kin  # noqa: E402

_spec = importlib.util.spec_from_file_location("camcheck", HERE.parents[1] / "hardware" / "simul_rail" / "tools" / "check_layout_10ft_D_cameras.py")
cc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cc)
SQS = oc.SQS


def visible_flags(model, d, arm_bodies, head_geom, cs, off, centres, top, piece_mm=None):
    """cs = (p_world_m, R, f, w, h, p_mm). Returns two dicts square -> bool (visible: in frame AND the ray is not blocked by the arm / carriage)."""
    pw, R, f, w, h, pmm = cs
    out, out_of_frame = [], []
    for dz in (0.0005, (piece_mm if piece_mm is not None else oc.PIECE_TOP_MM) * 0.001):
        pts = np.array([[centres[s][0], centres[s][1], top + dz] for s in SQS])
        mm = pts * 1000.0
        mm[:, 1] -= off                                   # world y -> the file's table y
        u, v, z = cc.project(R, pmm, f, w, h, mm)
        inf = cc.in_frame(u, v, z, w, h)
        vis = {}
        for i, s in enumerate(SQS):
            if not inf[i]:
                vis[s] = False
            else:
                vis[s] = not oc.blocked(model, d, pw, pts[i], arm_bodies, head_geom)
        out.append(vis)
        out_of_frame.append([s for i, s in enumerate(SQS) if not inf[i]])
    visible_flags.last_oof = out_of_frame
    return out


def cam_specs(J, xp_mm, row, extra=None):
    """Specs of the row's pair at platform x `xp_mm` (aim rule of the coverage check); `extra` = more (platform_x, platform_y) head positions, same optics."""
    off = J["world_y_offset_mm"]
    base = [c for c in J["cameras"] if c["row"] == row]
    items = [(c["platform_x"], c["platform_y"], c) for c in base] + [(x, y, base[0]) for x, y in (extra or [])]
    res = []
    for cx, cy, c in items:
        w, h = c["image_px"]
        f = (w / 2) / np.tan(np.radians(c["hfov_deg"] / 2))
        sgn = 1.0 if cy > 0 else -1.0
        p_mm = np.array([xp_mm + cx, float(cy), float(c["z_above_table"])])
        near = min(abs(b["y_near"]) for b in J["boards"] if b["row"] == row)
        R = cc.look_at(p_mm, [xp_mm, sgn * (near + 254.0), 0.0])
        pw = np.array([p_mm[0] * 0.001, (cy + off) * 0.001, c["z_above_table"] * 0.001])
        res.append((pw, R, f, w, h, p_mm))
    return res


PIECE_MM = None          # the board's real king height (file: camera_assumption.boards_sets), set per board in run_board


def run_board(J, bi):
    global PIECE_MM
    Jb = sl.compat_bwood(J)
    L, bd = rail_bwood.build(Jb, bi)
    L = L.with_(carriage_boxes=sl.carriage_boxes(J), extra_statics=L.extra_statics + sl.static_boxes(J))
    model, meta = scene.build(L, with_pieces=False, arm="ext:140,150")
    kin = Kin(model, meta, 0)
    board = sorted(J["boards"], key=lambda b: (b["row"], b["index"]))[bi]
    PIECE_MM = J["camera_assumption"]["boards_sets"][board["id"]]["king_mm"] if "boards_sets" in J["camera_assumption"] else None
    sx = board["centre_x"] * 0.001
    lo, hi = [v * 0.001 for v in J["travel"]["pan_axis_x"]]
    station = board["station_pan_x"] * 0.001
    top = L.board_top
    centres = {s: np.asarray(L.square_xy(s), float) for s in SQS}
    king = L.piece_height("king")
    arm_bodies = {i for i in range(model.nbody) if (model.body(i).name or "").startswith("r0_")}
    head_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "r0_cb3")
    off = J["world_y_offset_mm"]
    rest = np.asarray(armmod.HOME_Q, float)

    def at(pan_x):
        kin.set_rail(pan_x - sx)

    def ik_ok(s):
        return oc.solve_pose(kin, L, centres[s], top + 0.65 * king) is not None

    at(station)
    no_ik = [s for s in SQS if not ik_ok(s)]
    slide = {}
    for s in no_ik:                                       # nearest carriage position (10 mm steps, inside the travel) with a grasp pose for this square
        found = None
        for k in range(1, 120):
            for sign in (1, -1):
                x = station + sign * k * 0.01
                if lo <= x <= hi:
                    at(x)
                    if ik_ok(s):
                        found = round(x * 1000.0, 1)
                        break
            if found is not None:
                break
        slide[s] = found
    positions = [round(station * 1000.0, 1)] + sorted({v for v in slide.values() if v is not None})
    recs = []
    for pan_mm in positions:
        at(pan_mm * 0.001)
        kin.fk(rest)
        d = kin.d
        xp = pan_mm - J["platform"]["pan_axis_offset"]
        specs = cam_specs(J, xp, board["row"])
        cams, oofs = [], []
        for cs in specs:
            v_sq, v_tp = visible_flags(model, d, arm_bodies, head_geom, cs, off, centres, top, PIECE_MM)
            cams.append((v_sq, v_tp))
            oofs.append(visible_flags.last_oof)
        hid_sq = [s for s in SQS if not any(c[0][s] for c in cams)]
        hid_tp = [s for s in SQS if not any(c[1][s] for c in cams)]
        rec = {"rev": J["rev"], "board": board["id"], "king_mm": PIECE_MM, "hfov_deg": J["cameras"][0]["hfov_deg"], "pan_x": pan_mm, "role": "station" if pan_mm == positions[0] else "slide station", "arm": "stock rest (arm.HOME_Q)",
               "cameras": [{"camera": c["name"], "squares_visible": sum(cm[0].values()), "piece_tops_visible": sum(cm[1].values()),
                            "squares_hidden": [s for s in SQS if not cm[0][s]], "piece_tops_hidden": [s for s in SQS if not cm[1][s]],
                            "squares_out_of_frame": oo[0], "piece_tops_out_of_frame": oo[1]}
                           for c, cm, oo in zip([c for c in J["cameras"] if c["row"] == board["row"]], cams, oofs)],
               "hidden_from_both_squares": hid_sq, "hidden_from_both_piece_tops": hid_tp}
        if hid_sq or hid_tp:                              # geometry only: which head position would see every hidden square / top
            need = set(hid_sq) | set(hid_tp)
            sgn = 1.0 if board["row"] == 2 else -1.0
            cand = [(float(x), float(sgn * y)) for x in range(-380, -169, 30) for y in (10, 30, 50, 70, 90)]
            good = []
            for (cx, cy), cs in zip(cand, cam_specs(J, xp, board["row"], extra=cand)[2:]):
                v_sq, v_tp = visible_flags(model, d, arm_bodies, head_geom, cs, off, centres, top, PIECE_MM)
                if all(v_sq[s] for s in hid_sq) and all(v_tp[s] for s in hid_tp):
                    good.append([cx, cy])
            rec["head_positions_that_see_every_hidden_one"] = good
        recs.append(rec)
    return {"board": board["id"], "no_ik_squares": no_ik, "slide_stations": slide}, recs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout"); ap.add_argument("out"); ap.add_argument("--boards", default="0,1,2,3,4,5,6,7"); ap.add_argument("--hfov", type=float, default=0.0, help="override the cameras' horizontal FOV (deg), e.g. the overall minimum from the file")
    a = ap.parse_args()
    J = sl.load(a.layout)
    if a.hfov:
        for c in J["cameras"]:
            c["hfov_deg"] = a.hfov
    for bi in [int(b) for b in a.boards.split(",")]:
        t0 = time.time()
        meta, recs = run_board(J, bi)
        with open(a.out, "a") as fh:
            fh.write(json.dumps({"meta": meta, "wall_s": round(time.time() - t0)}) + "\n")
            for r in recs:
                fh.write(json.dumps(r) + "\n")
        print(json.dumps(meta), len(recs), "positions", round(time.time() - t0), "s", flush=True)


if __name__ == "__main__":
    main()
