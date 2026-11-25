"""Paired-capture format (percep-model <-> percep-probe), one JSON file per captured board (`board_<id>.json`).
A board is read by several views at the SAME physical static position; this file is the input of shared_error.py and of the
calibration / gate evaluation. Units: square units, a1 CORNER at (0,0), x along files, y along ranks, z up (see read_view.py).
{
 "format": "chess-bot paired capture v1",
 "board_id": "20261123_141500_b007",
 "session": "20261123_1415",               # block id for group bootstrap (same lamp, same set, same sitting)
 "fen": "8/8/3Q4/...",                     # piece placement, ANY position (illegal allowed: no kings, 9 queens, pawns on rank 1/8)
 "labels": [64 ints],                      # classes 0 empty, 1..6 PNBRQK, 7..12 pnbrqk; index r*8+f, a1=0 (must equal the FEN)
 "label_source": "human" | "placement_log" | "reader_confirmed",   # reader_confirmed = a model read a human accepted: NOT independent
 "label_checked_by": "label_ui" | null,    # "label_ui" once a human confirmed
 "set": "stock_plastic", "board": "folding_27mm", "lighting": {"lamp": "warm_dim", "lux": 40, "notes": ""},
 "views": [
  {"camera": "overhead" | "diagonal" | "wrist",
   "image": "relative/path.jpg",           # RAW frame; reader undistorts with calib/camera_intrinsics_<camera>.json
   "calib_version": "calib/<dir or git sha>",   # intrinsics+extrinsics used; stale ones must not be mixed
   "pose": {"R": 3x3, "t": 3, "frame": "camera<-board, square units", "source": "calibration" | "twin_fk_handeye"},
   "wrist": {"range_cm": 8.0, "elevation_deg": 50.0, "joint_state": [6]}   # wrist views only; elevation = camera above board plane
  }, ...],
 "occluded": {"<view index>": [square indices known occluded by arm/hand]}   # optional; reader's own `visible` is separate
}
"""
import json

import numpy as np

CAMERAS = ("overhead", "diagonal", "wrist")
SOURCES = ("human", "placement_log", "reader_confirmed")


def validate(d):
    """Raises ValueError with the first problem; returns the dict."""
    def need(c, m):
        if not c:
            raise ValueError(m)
    need(d.get("format") == "chess-bot paired capture v1", "format")
    y = d.get("labels")
    need(isinstance(y, list) and len(y) == 64 and all(isinstance(v, int) and 0 <= v <= 12 for v in y), "labels must be 64 ints in 0..12")
    need(d.get("label_source") in SOURCES, f"label_source in {SOURCES}")
    need(d.get("session"), "session (group id) required")
    need(fen_to_labels(d["fen"]) == y, "fen and labels disagree")
    need(len(d.get("views", [])) >= 2, "need >= 2 views")
    for i, v in enumerate(d["views"]):
        need(v.get("camera") in CAMERAS, f"view {i} camera")
        need(v.get("image") and v.get("calib_version"), f"view {i} image/calib_version")
        p = v.get("pose") or {}
        need(np.array(p.get("R", [])).shape == (3, 3) and np.array(p.get("t", [])).shape == (3,), f"view {i} pose R,t")
        if v["camera"] == "wrist":
            need("elevation_deg" in v.get("wrist", {}) and "range_cm" in v["wrist"], f"view {i} wrist elevation_deg/range_cm")
    return d


def fen_to_labels(fen):
    sym = {c: i + 1 for i, c in enumerate("PNBRQK")} | {c: i + 7 for i, c in enumerate("pnbrqk")}
    rows = fen.split(" ")[0].split("/")
    if len(rows) != 8:
        raise ValueError("fen needs 8 ranks")
    out = [0] * 64
    for ri, row in enumerate(rows):
        r, f = 7 - ri, 0
        for ch in row:
            if ch.isdigit():
                f += int(ch)
            else:
                out[r * 8 + f] = sym[ch]
                f += 1
        if f != 8:
            raise ValueError("rank does not have 8 files")
    return out


def pairs(boards, reads, fixed=("overhead", "diagonal"), other="wrist"):
    """boards: validated dicts; reads[(board_id, view_index)] = (64,) argmax classes. Returns arrays for shared_error.by/shared_error:
    y, a (best fixed view, here the first fixed view that exists), b (wrist), groups (session), wrist_el_bin, plus board ids.
    One row per physical square per wrist view; fixed-camera read is paired by square."""
    Y, A, B, G, E, BID = [], [], [], [], [], []
    for d in boards:
        fx = [i for i, v in enumerate(d["views"]) if v["camera"] in fixed]
        wr = [i for i, v in enumerate(d["views"]) if v["camera"] == other]
        if not fx or not wr:
            continue
        for w in wr:
            el = d["views"][w]["wrist"]["elevation_deg"]
            ebin = "<45" if el < 45 else "45-60" if el < 60 else ">=60"
            Y += d["labels"]; A += list(reads[(d["board_id"], fx[0])]); B += list(reads[(d["board_id"], w)])
            G += [d["session"]] * 64; E += [ebin] * 64; BID += [d["board_id"]] * 64
    return np.array(Y), np.array(A), np.array(B), np.array(G), np.array(E), np.array(BID)
