"""Pure calibration maths for the standard procedure (docs/CALIBRATION.md, ik_chess/real/calibrate.py): no hardware, no cameras.

* choose_anchors(fen)                  the empty squares to teach: as spread as the position allows (corners of the empty area)
* parse_jog(text, files_dir, ranks_dir)  "f+3 r-2 z-1" -> a robot-frame displacement (m); f = toward the h-file, r = toward rank 8
* anchor_fit(bm, taught, hover_mm)     the board model moved onto the taught square centres (refine_board_model) + the gates
* similarity(P, M)                     2-D similarity fit model points -> measured points (scale, yaw, shift, rms)
* wrist_metrics(offsets)               wrist_board.look offsets -> n corners, mean offset, scale vs the model, rms
* gate(name, value, limit, ...)        one PASS / WARN / FAIL record

Every number a gate checks is in GATES so the doc, the code and the report quote the same limits."""
from __future__ import annotations

import re

import numpy as np

FILES = "abcdefgh"

# The acceptance limits (mm unless noted). Changing one is a procedure change: update docs/CALIBRATION.md too.
GATES = {
    "anchor_resid_max_mm": 3.0,      # every taught anchor within this of the fitted board
    "anchor_rms_mm": 2.0,            # rms of the anchors' residuals
    "anchor_scale_tol": 0.015,       # taught square size vs the board's (42 mm): 1.5 %
    "anchor_alias_mm": 15.0,         # one anchor this far off while the rest fit: it was taught on the wrong square
    "touch_dz_warn_mm": 4.0,         # powered touch-down vs the model's top surface
    "wrist_min_corners": 6,          # a wrist look needs this many confirmed lattice corners
    "wrist_offset_mm": 4.0,          # after teaching, the wrist camera sees the lattice this close to the model
    "wrist_scale_tol": 0.02,         # the wrist camera's square size vs 42 mm: 2 %
    "wrist_height_consistency_mm": 3.0,   # the same square seen from two heights: offsets agree to this
    "checkup_offset_mm": 3.0,        # the checkup: every square's lattice offset under this
}


def gate(name: str, value, limit, ok: bool | None = None, warn: bool = False, unit: str = "mm", note: str = "") -> dict:
    """One gate record. ok None = compare |value| <= limit. warn=True: a miss is a WARN, not a FAIL."""
    if ok is None:
        ok = value is not None and abs(float(value)) <= float(limit)
    status = "PASS" if ok else ("WARN" if warn else "FAIL")
    v = None if value is None else (round(float(value), 3) if isinstance(value, (int, float, np.floating, np.integer)) else value)
    return dict(name=name, status=status, value=v, limit=limit, unit=unit, note=note)


def sq_index(name: str) -> tuple[int, int]:
    return FILES.index(name[0]), int(name[1]) - 1


def choose_anchors(fen: str | None, n: int = 4) -> list[str]:
    """The n empty squares to teach, spread as far as the position allows: the empty squares nearest the four corners of
    the board (then the centre for a 5th), preferring squares with few pieces around them (<= 2 of the 8 neighbours: the jaw
    goes down to ~15 mm there). With the start position these are a3, h3, h6, a6."""
    import chess
    board = chess.Board(fen) if fen else chess.Board()
    empty = [chess.square_name(s) for s in chess.SQUARES if board.piece_at(s) is None]
    if len(empty) < 3:
        raise ValueError("fewer than 3 empty squares: nothing to teach on")

    def crowd(name):
        f, r = sq_index(name)
        return sum(1 for df in (-1, 0, 1) for dr in (-1, 0, 1) if (df or dr) and 0 <= f + df < 8 and 0 <= r + dr < 8
                   and board.piece_at(chess.square(f + df, r + dr)) is not None)
    for limit in (2, 4, 8):
        pool = [s for s in empty if crowd(s) <= limit]
        if len(pool) >= max(n, 3):
            break
    targets = [(0, 0), (7, 0), (7, 7), (0, 7), (3.5, 3.5)]
    out = []
    for t in targets[:max(n, 3)]:
        cand = [s for s in pool if s not in out]
        best = min(cand, key=lambda s: (sq_index(s)[0] - t[0]) ** 2 + (sq_index(s)[1] - t[1]) ** 2)
        out.append(best)
    return out[:n]


JOG_TOKEN = re.compile(r"^([frxyz])\s*([+-]\d+(?:\.\d+)?)$")


def parse_jog(text: str, files_dir, ranks_dir) -> np.ndarray | None:
    """'f+3 r-2.5 z-1' -> displacement (m, robot frame). f: along files_dir (toward the h-file), r: along ranks_dir
    (toward rank 8), x/y/z: the robot frame. None if the text is not a jog."""
    toks = [t for t in re.split(r"[\s,;]+", text.strip().lower()) if t]
    if not toks:
        return None
    d = np.zeros(3)
    fd = np.asarray(files_dir, float)[:3]
    rd = np.asarray(ranks_dir, float)[:3]
    fd2 = np.array([fd[0], fd[1], 0.0]) / max(np.linalg.norm(fd[:2]), 1e-9)
    rd2 = np.array([rd[0], rd[1], 0.0]) / max(np.linalg.norm(rd[:2]), 1e-9)
    for t in toks:
        m = JOG_TOKEN.match(t)
        if not m:
            return None
        axis, mm = m.group(1), float(m.group(2)) / 1000.0
        if axis == "f":
            d += mm * fd2
        elif axis == "r":
            d += mm * rd2
        else:
            d["xyz".index(axis)] += mm
    return d


def similarity(P, M):
    """2-D similarity (scale s, rotation, shift) taking points P onto M (both (n, 2), any units). -> dict(scale, yaw_deg,
    shift, rms, resid). n >= 2."""
    P, M = np.asarray(P, float)[:, :2], np.asarray(M, float)[:, :2]
    cp, cm = P.mean(0), M.mean(0)
    A, B = P - cp, M - cm
    H = A.T @ B
    th = float(np.arctan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1]))
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    denom = float((A ** 2).sum())
    s = float(np.trace(R.T @ B.T @ A) / denom) if denom > 1e-12 else 1.0
    pred = s * A @ R.T + cm
    resid = np.linalg.norm(pred - M, axis=1)
    return dict(scale=s, yaw_deg=float(np.degrees(th)), shift=(cm - cp).tolist(), rms=float(np.sqrt((resid ** 2).mean())),
                resid=resid.tolist())


def anchor_fit(bm, taught: dict, hover_mm: float = 0.0):
    """taught: {square: commanded TCP xyz (mm, robot frame) with the jaw over that square's centre}. -> (new board model,
    report with gates). The model keeps its shape (square size, tilt); x, y and yaw move (refine_board_model). z is NOT
    changed here (touch_fit does that, after a separate decision)."""
    from .boardlayout import refine_board_model
    names = list(taught)
    if len(names) < 3:
        raise ValueError("need 3 or more taught anchors (4 spread ones recommended)")
    flat = {n: [float(taught[n][0]), float(taught[n][1]), float(bm.top_surface_z_mm) + hover_mm] for n in names}
    new, rep = refine_board_model(bm, flat, hover_mm=hover_mm)
    res = rep["residuals_mm"]
    rms = float(np.sqrt(np.mean(np.square(list(res.values())))))
    worst = max(res, key=res.get)
    gates = [gate("anchor residual (worst: %s)" % worst, res[worst], GATES["anchor_resid_max_mm"]),
             gate("anchor residual rms", rms, GATES["anchor_rms_mm"]),
             gate("taught square size vs board", (rep["scale_ratio"] - 1.0) * 100.0, GATES["anchor_scale_tol"] * 100.0, unit="%",
                  note=f"scale {rep['scale_ratio']:.4f}: a few % off means the arm's kinematics, not the board, are off")]
    # one anchor a square off while the others agree: name it (a fit through it smears the error over every anchor)
    if len(names) >= 4 and res[worst] > GATES["anchor_alias_mm"]:
        rest = {k: v for k, v in taught.items() if k != worst}
        _, rep2 = refine_board_model(bm, {n: [float(rest[n][0]), float(rest[n][1]), float(bm.top_surface_z_mm) + hover_mm] for n in rest},
                                     hover_mm=hover_mm)
        if max(rep2["residuals_mm"].values()) <= GATES["anchor_resid_max_mm"]:
            gates.append(gate(f"anchor {worst} disagrees with the others", res[worst], GATES["anchor_resid_max_mm"],
                              note=f"the other {len(rest)} fit within {max(rep2['residuals_mm'].values()):.1f} mm: re-teach {worst} "
                                   "(the jaw was probably over a neighbouring square)"))
    xy_cols = np.array([bm.square_center(n)[:2] for n in names])
    span_f = max(sq_index(n)[0] for n in names) - min(sq_index(n)[0] for n in names)
    span_r = max(sq_index(n)[1] for n in names) - min(sq_index(n)[1] for n in names)
    gates.append(gate("anchor spread (files x ranks)", f"{span_f + 1} x {span_r + 1}", "4 x 3", ok=span_f >= 3 and span_r >= 2, unit="squares",
                      note="anchors too close together extrapolate yaw errors to the far squares"))
    report = dict(residuals_mm=res, rms_mm=round(rms, 2), shift_mm=rep["shift_mm"], yaw_deg=round(rep["yaw_deg"], 3),
                  scale_ratio=round(rep["scale_ratio"], 4), n=len(names), gates=gates, model_xy_before=xy_cols.round(1).tolist())
    return new, report


def touch_fit(bm, touches_z_mm: dict, tip_below_tcp_mm: float):
    """touches_z_mm: {square: commanded TCP z (mm) when the closed jaw tip met the board}. -> report: the board top each
    touch implies, its mean offset dz from the model's top_surface_z_mm, the spread, and a tilt estimate (3+ points)."""
    names = list(touches_z_mm)
    tops = {n: float(touches_z_mm[n]) - tip_below_tcp_mm for n in names}
    dzs = np.array([tops[n] - float(bm.top_surface_z_mm) for n in names])
    rep = dict(tops_mm={n: round(v, 2) for n, v in tops.items()}, dz_mm=round(float(dzs.mean()), 2),
               spread_mm=round(float(dzs.max() - dzs.min()), 2) if len(dzs) > 1 else 0.0)
    if len(names) >= 3:
        P = np.array([bm.square_center(n)[:2] for n in names])
        A = np.c_[np.ones(len(P)), P]
        coef, *_ = np.linalg.lstsq(A, dzs, rcond=None)
        rep["tilt_mm_per_100mm"] = [round(float(coef[1]) * 100, 2), round(float(coef[2]) * 100, 2)]
    rep["gates"] = [gate("touch-down height vs model top", rep["dz_mm"], GATES["touch_dz_warn_mm"], warn=True,
                         note="powered contact height minus the model's top surface (tip assumed "
                              f"{tip_below_tcp_mm:.1f} mm below the TCP)")]
    return rep


def wrist_metrics(offsets) -> dict:
    """wrist_board.WristBoard.look offsets [(f, r, dx_mm, dy_mm, pm_m)] -> n, mean offset (mm), the similarity fit
    model -> measured (scale, rms)."""
    n = len(offsets)
    if n == 0:
        return dict(n=0, dx=None, dy=None, offset=None, scale=None, rms=None)
    d = np.array([[o[2], o[3]] for o in offsets], float)
    P = np.array([np.asarray(o[4], float)[:2] * 1000.0 for o in offsets])
    M = P + d
    out = dict(n=n, dx=round(float(np.median(d[:, 0])), 2), dy=round(float(np.median(d[:, 1])), 2))
    out["offset"] = round(float(np.hypot(out["dx"], out["dy"])), 2)
    if n >= 3 and np.ptp(P, axis=0).max() > 1.0:
        sim = similarity(P, M)
        out["scale"], out["rms"] = round(sim["scale"], 4), round(sim["rms"], 2)
    else:
        out["scale"], out["rms"] = None, None
    return out
