"""Set the starting position up from pieces standing on the table beside the board (2026-12-03, long arm).

The inventory is a JSON file, one entry per piece on the table:
    {"R9": {"letter": "p", "xy_mm": [169.0, 335.4], "square": null, "done": false, "fails": 0, "note": ""}, ...}
(positions from the fixed cameras, table_pieces.find or a hand-checked list; letters are FEN: P white pawn, p black pawn). Each run:
  1. gives every table piece a free start square of its own type, nearest first (Hungarian on the distances);
  2. repeatedly takes the piece whose nearest neighbour on the table is farthest (the least crowded one), hovers over it, re-centres on it with
     the wrist camera (Session.place_from_table: that correction is carried to its group), picks it and sets it on its square;
  3. checks the move with the fixed cameras (image change at the table spot and at the square) and rewrites the inventory after every piece:
     run again to resume. A failed piece gets fails += 1 and waits until the others are done; --max N limits the pieces per run.
`survey`: hover over each listed piece and keep the wrist photo (no grasp), to read the types before the picks.
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import chess
import numpy as np

START = {"P": ["a2", "b2", "c2", "d2", "e2", "f2", "g2", "h2"], "p": ["a7", "b7", "c7", "d7", "e7", "f7", "g7", "h7"],
         "R": ["a1", "h1"], "r": ["a8", "h8"], "N": ["b1", "g1"], "n": ["b8", "g8"], "B": ["c1", "f1"], "b": ["c8", "f8"],
         "Q": ["d1"], "q": ["d8"], "K": ["e1"], "k": ["e8"]}


def load(path):
    return json.loads(Path(path).read_text())


def save(path, inv):
    tmp = Path(str(path) + ".tmp")
    tmp.write_text(json.dumps(inv, indent=1) + "\n")
    tmp.replace(path)


def board_of(inv) -> chess.Board:
    b = chess.Board(None)
    for e in inv.values():
        if e.get("done") and e.get("square"):
            b.set_piece_at(chess.parse_square(e["square"]), chess.Piece.from_symbol(e["letter"]))
    return b


def assign(inv, L):
    """Every table piece without a square gets a free start square of its letter, nearest first (scipy's Hungarian)."""
    from scipy.optimize import linear_sum_assignment
    taken = {e["square"] for e in inv.values() if e.get("square")}
    for letter, squares in START.items():
        free = [s for s in squares if s not in taken]
        ids = [k for k, e in inv.items() if e["letter"] == letter and not e.get("square") and not e.get("done")]
        if not ids or not free:
            continue
        C = np.array([[np.linalg.norm(np.asarray(inv[k]["xy_mm"]) / 1000.0 - L.square_xy(s)) for s in free] for k in ids])
        rows, cols = linear_sum_assignment(C)
        for r, c in zip(rows, cols):
            inv[ids[r]]["square"] = free[c]
            taken.add(free[c])
    return inv


def next_piece(inv, max_fails=2):
    """The least crowded table piece still to place (fewest failures first)."""
    todo = [k for k, e in inv.items() if not e.get("done") and e.get("square") and e.get("fails", 0) < max_fails]
    if not todo:
        return None
    left = [k for k, e in inv.items() if not e.get("done")]

    def room(k):
        p = np.asarray(inv[k]["xy_mm"], float)
        d = [np.linalg.norm(p - np.asarray(inv[o]["xy_mm"], float)) for o in left if o != k]
        return min(d) if d else 1e9
    # short pieces first: the push grasp pushes at the grasp height, above a king's or queen's centre of mass (three tall pieces tipped over on
    # 2026-12-03); pawns, rooks, knights and bishops stand it
    tall = {"k": 2, "q": 2, "b": 1}
    return max(todo, key=lambda k: (-inv[k].get("fails", 0), -tall.get(inv[k]["letter"].lower(), 0), room(k)))


def _change(before, after, cam, xyz_mm, r_px=14):
    """Mean |after - before| (grey levels) in a disc around the projection of xyz_mm: did something appear / leave there?"""
    import cv2
    if before is None or after is None:
        return None
    uv = cam.project(np.array([xyz_mm]))[0]
    h, w = before.shape[:2]
    if not (0 <= uv[0] < w and 0 <= uv[1] < h):
        return None
    m = np.zeros((h, w), np.uint8)
    cv2.circle(m, (int(uv[0]), int(uv[1])), r_px, 1, -1)
    d = np.abs(cv2.cvtColor(after, cv2.COLOR_RGB2GRAY).astype(np.float32) - cv2.cvtColor(before, cv2.COLOR_RGB2GRAY).astype(np.float32))
    return float(d[m.astype(bool)].mean())


def run(sess, inv_path, max_pieces=None, survey=False, only=None):
    """Place pieces from the table (see the module doc). -> the inventory."""
    from .cameras import CvCamera  # noqa: F401  (the rig's cameras are already open in the session)
    import cv2
    if getattr(sess, "mode", None) == "dry-run":       # a dry run never rewrites the real inventory (2026-12-04: one marked a simulated piece placed)
        dry = Path(str(inv_path) + ".dry.json")
        dry.write_text(Path(inv_path).read_text())
        inv_path = dry
    inv = load(inv_path)
    L = sess.twin.L
    assign(inv, L)
    save(inv_path, inv)
    cams = {}
    try:
        from board_geometry import Camera
        cams = {c["name"]: Camera.from_dict(c) for c in json.loads(Path(sess.cfg.extrinsics_overhead).read_text())}
    except Exception:                       # noqa: BLE001
        pass
    if survey:
        ids = [k for k in (only or inv) if not inv[k].get("done")]
        if only is None:                    # one sweep around the base (left group to right group), not back and forth
            ids.sort(key=lambda k: -np.arctan2(inv[k]["xy_mm"][1], inv[k]["xy_mm"][0]))
        for k in ids:
            e = inv[k]
            typ = {"p": "pawn", "n": "knight", "b": "bishop", "r": "rook", "q": "queen", "k": "king"}[e["letter"].lower()]
            xy = np.asarray(e["xy_mm"], float) / 1000.0
            # the piece's own colour against the table (locate_piece's square-based background is for the board); 2026-12-04: the refined
            # position is kept, so the picks start from it (a look that moved more than 20 mm is not trusted: a neighbour may have caught it)
            new, info = sess.hover_piece(board_of(inv), f"survey_{k}", xy, typ, height=sess.cfg.wrist_look_height_m, plane_z=sess.table_z(xy),
                                         max_looks=2, colour="white" if e["letter"].isupper() else "black")
            moved = float(np.linalg.norm(np.asarray(new, float) - xy)) * 1000.0
            looks = info.get("looks", [])
            if looks and looks[0].get("accepted") and moved < 20.0:
                e.setdefault("xy0_mm", e["xy_mm"])
                e["xy_mm"] = [round(float(v) * 1000.0, 1) for v in np.asarray(new, float)[:2]]
            e["survey"] = {"moved_mm": round(moved, 1), "looks": len(looks), "accepted": bool(looks and looks[-1].get("accepted")),
                           "why": next((lk.get("why") for lk in looks if lk.get("why")), None)}
            save(inv_path, inv)
            sess.out(f"  survey {k} ({e['letter']}): {e['survey']}")
            sess.event("survey", piece=k, letter=e["letter"], xy_mm=e["xy_mm"], **e["survey"])
        sess.go_home(board_of(inv))
        return inv
    if not sess.at_home():                  # a run that stopped at a grasp: let go of whatever the jaw holds before the trip home
        sess.open_jaw_here()
    n = 0
    while max_pieces is None or n < max_pieces:
        k = next_piece(inv) if only is None else next((x for x in only if not inv[x].get("done") and inv[x].get("square")), None)
        if k is None:
            break
        temp = getattr(getattr(sess, "driver", None), "last_temp", None)
        if temp and max(temp) >= sess.cfg.temp_stop_c:
            sess.out(f"STOP: a servo reads {max(temp)} C (limit {sess.cfg.temp_stop_c:.0f}; per joint {temp}): letting it cool")
            sess.event("temp_stop", temp=temp)
            break
        e = inv[k]
        board = board_of(inv)
        xy0 = np.asarray(e["xy_mm"], float) / 1000.0
        table = [(o["letter"], tuple(np.asarray(o["xy_mm"], float) / 1000.0)) for kk, o in inv.items() if kk != k and not o.get("done")]
        sess.out(f"=== setup: {k} ({e['letter']}) from the table ({e['xy_mm'][0]:.0f}, {e['xy_mm'][1]:.0f}) mm -> {e['square']}  "
                 f"[{sum(1 for o in inv.values() if o.get('done'))} of {len(inv)} placed]")
        sess.snap_home(board)              # snap_home: lifts 50 mm straight up first when no direct path home exists (a run that stopped at a grasp)
        before = {v: (sess.rig[v].latest() if v in sess.rig else None) for v in ("overhead", "diagonal")}
        sess.last_table_shift = None
        t0 = time.time()
        try:
            plan = sess.place_from_table(board, e["letter"], xy0, e["square"], table)
            ok = bool(plan.ok)
            why = plan.why
        except Exception as ex:             # noqa: BLE001  (a plan failure or an abort: logged, the piece waits)
            ok, why = False, f"{type(ex).__name__}: {ex}"
            if "SafetyAbort" in type(ex).__name__ or "abort" in str(ex).lower():
                e["fails"] = e.get("fails", 0) + 1
                e["note"] = why
                save(inv_path, inv)
                if "closed on nothing" not in str(ex) or (getattr(sess, "estop", None) is not None and sess.estop.tripped()):
                    raise
                # a miss (2026-12-04): the jaw is empty at the grasp pose; open it, go home and carry on with the next piece (the run used to end here)
                sess.out(f"  {k}: missed (the jaw closed on nothing): opening, going home, next piece")
                sess.event("setup_piece", piece=k, letter=e["letter"], square=e["square"], ok=False, why=why)
                sess.open_jaw_here()
                sess.snap_home(board)
                n += 1
                continue
        sh = getattr(sess, "last_table_shift", None)
        if sh is not None:                   # the wrist look's correction holds for the whole group: keep it for the next picks
            for kk, o in inv.items():
                if not o.get("done") and np.linalg.norm(np.asarray(o["xy_mm"], float) / 1000.0 - xy0) < sess.cfg.table_group_m:
                    o["xy_mm"] = [round(float(v), 1) for v in (np.asarray(o["xy_mm"], float) + np.asarray(sh) * 1000.0)]
        if ok:
            sess.go_home(board)
            time.sleep(0.5)
            after = {v: (sess.rig[v].latest() if v in sess.rig else None) for v in ("overhead", "diagonal")}
            sq_xyz = np.r_[L.square_xy(e["square"]) * 1000.0, L.board_top * 1000.0 + 15.0]
            src = np.asarray(e["xy_mm"], float)
            src_xyz = np.r_[src, sess.table_z(src / 1000.0) * 1000.0 + 15.0]
            chg = {v: {"square": _change(before[v], after[v], cams[v], sq_xyz) if v in cams else None,
                       "table": _change(before[v], after[v], cams[v], src_xyz) if v in cams else None} for v in before}
            if sess.rec is not None:
                for v, im in after.items():
                    if im is not None:
                        cv2.imwrite(str(sess.rec.dir / f"setup_{k}_{e['square']}_{v}.jpg"), cv2.cvtColor(im, cv2.COLOR_RGB2BGR))
            seen = [c["square"] for c in chg.values() if c["square"] is not None]
            moved = max(seen) if seen else None
            e["done"], e["placed_at"], e["check"] = True, time.strftime("%H:%M:%S"), chg
            sess.out(f"  {k} on {e['square']} ({time.time() - t0:.0f} s); camera change at the square {chg}")
            sess.event("setup_piece", piece=k, letter=e["letter"], square=e["square"], ok=True, check=chg)
            if moved is not None and moved < 6.0:
                sess.out(f"  WARNING: neither camera saw a change on {e['square']}: the piece may not be there. Stopping for a look.")
                e["done"], e["note"] = False, "placed per the plan, cameras saw no change on the square"
                e["fails"] = e.get("fails", 0) + 1
                save(inv_path, inv)
                break
        else:
            e["fails"] = e.get("fails", 0) + 1
            e["note"] = why
            sess.out(f"  {k}: FAILED ({why}); it waits until the others are placed")
            sess.event("setup_piece", piece=k, letter=e["letter"], square=e["square"], ok=False, why=why)
        save(inv_path, inv)
        n += 1
    sess.go_home(board_of(inv))
    placed = sum(1 for o in inv.values() if o.get("done"))
    sess.out(f"setup: {placed} of {len(inv)} pieces placed; board {board_of(inv).board_fen()}")
    return inv
