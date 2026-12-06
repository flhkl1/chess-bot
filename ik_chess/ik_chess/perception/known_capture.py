"""Wrist-look capture on KNOWN positions (issue #21, cb-9r03): the operator sets up a position from a FEN, the arm visits the fixed wrist coverage set of `capture.py`
and saves every frame with its pose and joint state, and the board JSON is written FINISHED (labels = the FEN the operator set up), ready for `score_wristlook.py`.

It is `capture.py` Mode A with the scramble and the label_ui step replaced by a position list: same Coverage, same `capture_board`, same `RealCaptureIO` (the stashed twin plans,
the runner's Session executes through its safety layer), same board format (src/pieces/reader2/capture_format.py).

  python -m ik_chess.perception.known_capture plan  --coverage cov.npz --positions ik_chess/docs/wrist_look/positions.json   # NOTHING moves, no camera, no port
  python -m ik_chess.perception.known_capture run   --coverage cov.npz --positions ... --out DIR --no-prompt                  # DRY: replay frames, safety-validates every leg
  python -m ik_chess.perception.known_capture run   ... --real --i-am-at-the-robot                                            # REAL stock arm (see docs/REAL_CHECK_WRIST_LOOK.md)

The real arm is never commanded here unless `--real --i-am-at-the-robot` is given (the capture_real.build_session gate); this repo's tests only use dry sessions and a fake IO.
`label_source` is `human` with `label_checked_by` `operator_fen_setup`: the operator placed the pieces from the FEN and checked the board by eye against the printed diagram.
The reader never touched these labels."""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from . import capture as C

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_POSITIONS = ROOT / "docs" / "wrist_look" / "positions.json"
SLOW = 4.0          # the real path always runs --slow (time x4, capture_real.build_session)
OPERATOR = "operator_fen_setup"
GLYPH = {0: ".", 1: "P", 2: "N", 3: "B", 4: "R", 5: "Q", 6: "K", 7: "p", 8: "n", 9: "b", 10: "r", 11: "q", 12: "k"}


def load_positions(path=None):
    """[{name, fen, why}]; every FEN is parsed by percep-model's own fen_to_labels (any position, illegal allowed)."""
    d = json.loads(Path(path or DEFAULT_POSITIONS).read_text())
    cf = C.capture_format()
    out = []
    for p in d["positions"]:
        labels = cf.fen_to_labels(p["fen"])
        out.append(dict(name=p["name"], fen=p["fen"].split(" ")[0], why=p.get("why", ""), labels=labels, n_pieces=int(sum(v > 0 for v in labels))))
    names = [p["name"] for p in out]
    if len(set(names)) != len(names):
        raise ValueError(f"duplicate position names: {names}")
    return out


def diagram(labels):
    """ASCII board as the operator reads it: rank 8 on top, files a..h left to right (white pieces upper case)."""
    rows = []
    for r in range(7, -1, -1):
        rows.append(f"{r + 1}  " + " ".join(GLYPH[labels[r * 8 + f]] for f in range(8)))
    rows.append("   a b c d e f g h")
    return "\n".join(rows)


def plan_report(cov: C.Coverage, rig, positions, q_ready=None, vmax_deg_s=None, settle_s=0.7, grab_s=1.5):
    """What `run` would do, from the coverage file alone: per wrist view the joint target, the camera range/elevation and the squares it sees well; a motion-time lower bound.
    Nothing moves and nothing is opened. The exact time comes from the dry run (its validated plans); this is the quick pre-check."""
    from .probe_planner import joint_time
    from .wrist_library import square_view
    vmax = np.deg2rad(vmax_deg_s) if vmax_deg_s is not None else np.deg2rad(np.array([60.0, 60.0, 60.0, 90.0, 90.0]))
    rows, prev, motion = [], (np.asarray(q_ready, float)[:5] if q_ready is not None else np.asarray(cov.q[0], float)[:5]), 0.0
    for k, q in enumerate(np.asarray(cov.q, float)):
        T = np.asarray(cov.T[k], float)
        px, el, rg = square_view(rig, T, rig.wrist_K, rig.wrist_size)
        seen = np.flatnonzero(px >= 70.0)
        t = joint_time(prev, q[:5], vmax)
        motion += t
        prev = q[:5]
        rows.append(dict(view=k, q_deg=[round(float(v), 1) for v in np.rad2deg(q[:5])], range_cm=round(float(np.median(rg[seen]) / 10.0), 1) if len(seen) else None,
                         elevation_deg=round(float(np.median(el[seen])), 1) if len(seen) else None, squares_seen=[C.SQ[i] for i in seen], leg_s_fast=round(t, 1)))
    n = len(rows)
    per_board_fast = motion + n * (settle_s + grab_s)
    return dict(n_views=n, positions=[dict(name=p["name"], fen=p["fen"], n_pieces=p["n_pieces"]) for p in positions], views=rows,
                robot_time_fast_s=round(per_board_fast, 1), robot_time_slow_s=round(motion * SLOW + n * (settle_s + grab_s), 1),
                note="lower bound at assumed joint speed caps; --slow is time x4 for motion. The dry run prints the exact per-board robot_s of the validated plans.")


def finish_known(sess_dir, board_id, position, operator=OPERATOR):
    """Turn the draft the capture wrote into a FINISHED board: labels and FEN from the operator's position, label_source human. Validates with capture_format; removes the draft."""
    cf = C.capture_format()
    p = Path(sess_dir) / f"board_{board_id}.draft.json"
    d = json.loads(p.read_text())
    d.update(labels=[int(v) for v in position["labels"]], fen=C.labels_to_fen(position["labels"]), label_source="human", label_checked_by=operator,
             prefilled_by_reader=False, blind=False, position=position["name"], position_why=position.get("why", ""))
    cf.validate(d)
    out = p.parent / f"board_{board_id}.json"
    out.write_text(json.dumps(d))
    p.unlink()
    return out


def run_positions(io, rig, cov, sess, cal, positions, prompt=True, log=print, ask=input):
    """One capture per position, in order. Returns the finished board files. `io` is capture_board's io (RealCaptureIO on the arm, a dry session, or a fake in tests)."""
    done = []
    for k, pos in enumerate(positions):
        if prompt:
            ask(f"Position {k + 1}/{len(positions)} '{pos['name']}': set it up from this diagram (white at the bottom, a1 at the robot's a1 corner), check it by eye, hands clear, Enter:\n{diagram(pos['labels'])}\n")
        bid = C.capture_board(io, rig, cov, sess, cal, reader=None, log=log)
        done.append(finish_known(Path(sess.root) / sess.session_id, bid, pos))
    return done


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    pl = sub.add_parser("plan", help="print the position list, the wrist views and a time estimate. Moves nothing, opens nothing")
    pl.add_argument("--coverage", required=True)
    pl.add_argument("--positions", default=str(DEFAULT_POSITIONS))
    pl.add_argument("--config", default=None)
    pl.add_argument("--out", default=None, help="write the plan as JSON")
    r = sub.add_parser("run", help="capture every position: DRY (replay frames, validates every leg) unless --real --i-am-at-the-robot")
    r.add_argument("--coverage", required=True)
    r.add_argument("--positions", default=str(DEFAULT_POSITIONS))
    r.add_argument("--select", default=None, help="comma list of position names (default all)")
    r.add_argument("--out", required=True)
    r.add_argument("--config", default=None)
    r.add_argument("--frames", default=None, help="dry run: dir with overhead.jpg, diagonal.jpg, wrist.jpg")
    r.add_argument("--set", default="stock_plastic")
    r.add_argument("--lamp", default="unspecified")
    r.add_argument("--lux", type=float, default=None)
    r.add_argument("--no-prompt", action="store_true")
    r.add_argument("--record", default=None)
    r.add_argument("--real", action="store_true", help="REAL stock arm: needs --i-am-at-the-robot")
    r.add_argument("--i-am-at-the-robot", dest="i_am_at_the_robot", action="store_true")
    a = ap.parse_args(argv)
    from .rig import Rig
    rig = Rig.load(a.config)
    cov = C.Coverage.load(a.coverage)
    positions = load_positions(a.positions)
    if a.cmd == "plan":
        rep = plan_report(cov, rig, positions)
        for p in positions:
            print(f"\n== {p['name']}  ({p['n_pieces']} pieces)  {p['fen']}\n   {p['why']}\n{diagram(p['labels'])}")
        print(f"\n{rep['n_views']} wrist views per position; robot time per position about {rep['robot_time_slow_s'] / 60:.1f} min at --slow (lower bound), {rep['robot_time_fast_s'] / 60:.1f} min at normal speed")
        for v in rep["views"]:
            print(f"  view {v['view']:2d}  q(deg)={v['q_deg']}  range {v['range_cm']} cm  elev {v['elevation_deg']} deg  sees {len(v['squares_seen'])} squares")
        if a.out:
            Path(a.out).write_text(json.dumps(rep, indent=1))
        return
    if a.select:
        keep = set(a.select.split(","))
        positions = [p for p in positions if p["name"] in keep]
        if not positions:
            raise SystemExit(f"--select matched none of {sorted(keep)}")
    from . import capture_real as CR
    from .real_io import RealCaptureIO
    s, real = CR.build_session(a, rig)
    io = RealCaptureIO(s, rig, allow_motion=real)
    cal = C.calib_version(rig)
    sess = C.Session(Path(a.out) / "sessions", time.strftime("%Y%m%d_%H%M") + ("" if real else "_dry"), set_name=a.set, lamp=a.lamp, lux=a.lux)
    done = run_positions(io, rig, cov, sess, cal, positions, prompt=not a.no_prompt)
    print(json.dumps(dict(dry=io.dry, boards=[str(p) for p in done], plans_validated=len(io.validated), first_validated=io.validated[:3]), indent=1))
    s.close() if hasattr(s, "close") else None


if __name__ == "__main__":
    main()
