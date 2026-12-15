"""ONE 57 mm board, long arm (ext:140,150) centred on the board's near edge, no rail: executed far-corner check (#345 side question, 2026-12-02).
layout_for(0.057, "ext:140,150", near_gap=GAP, border=0.025, robot_white=True): the pan axis sits on the board's centre line, GAP mm from the playing area (75 mm is the minimum the layout allows for a 25 mm border,
100 mm is the long-arm default). Per square: a new world, the pawn on the square; OUT hop (pick the pawn at the square, put it 2 ranks inward, go_home), BACK hop (re-pick, put it down on the square, settle 0.5 s, go_home).
Reports the square's distance from the pan axis (reach), the approach tilt of the grasp at the square (OUT hop) and of the put-down (BACK hop), the pawn's lean and its error at rest, and any Fail (phase and reason).
Contact: --soft keeps the default pads; otherwise the stiff pads with friction 0.8 (user decision #364, scene.STIFF_PAD_CONTACT, PR #368). The shoulder spring is whatever scene.py has in the tree this runs from.
Usage: python single_board_corners.py GAP_MM a8,h8,... [--soft]"""
import sys, os, json, gc, time
from pathlib import Path
import numpy as np
import chess
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
from ik_chess.motion import Skills, Fail
from ik_chess.world import SimWorld
from ik_chess.geometry import layout_for
from ik_chess import scene
GAP = float(sys.argv[1]) / 1000.0
SQS = sys.argv[2].split(",")
SOFT = "--soft" in sys.argv
kw = {} if SOFT else dict(jaw_mu=0.8, jaw_contact=scene.STIFF_PAD_CONTACT)
spring = [scene.SPRING_K] if hasattr(scene, "SPRING_K") else "spring_law (measured, #399)"


def inward(sq):
    r = int(sq[1])
    return sq[0] + str(r + 2 if r <= 4 else r - 2)


def hop(w, L, mo, name, to, tag, sq, pan):
    mo.gh_bump = 0.0; mo.focus = None; mo._kind = "move"; mo.est_xy = None; mo._placed = None; mo._reach = {}
    rec = dict(tag=tag, to=to)
    try:
        mo.pick(name, np.asarray(w.pos(name)[:2], float))
        rec["grasp_tilt_deg"] = float(mo.grasp_plan["tilt"]) if getattr(mo, "grasp_plan", None) and "tilt" in mo.grasp_plan else None
        mo.place(np.asarray(L.square_xy(to), float), where=("sq", to))
        rec["place_tilt_deg"] = float(mo.tilt_used[-1]) if mo.tilt_used else None
        mo.srv.wait(0.5)
        rec["lean_deg"] = round(float(w.tilt_deg(name)), 1)
        mo.go_home()
        rec["err_mm"] = round(float(np.linalg.norm(w.pos(name)[:2] - np.asarray(L.square_xy(to))) * 1000), 2)
        rec["rest_tilt_deg"] = round(float(w.tilt_deg(name)), 1)
        rec["ok"] = bool(rec["err_mm"] < 5.0 and rec["rest_tilt_deg"] < 3.0)
    except Fail as e:
        rec.update(ok=False, fail=[e.phase, str(e)[:200]])
    return rec


print("SB", json.dumps(dict(commit=os.popen(f"git -C {ROOT} rev-parse --short HEAD").read().strip(), gap_mm=GAP * 1000, pads="default (soft)" if SOFT else "stiff, mu 0.8", spring=spring)), flush=True)
for sq in SQS:
    L = layout_for(0.057, "ext:140,150", near_gap=GAP, border=0.025, robot_white=True, piece_set="fide_c02")
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0, **kw)
    b = chess.Board(None); b.set_piece_at(chess.parse_square(sq), chess.Piece(chess.PAWN, chess.WHITE))
    w.setup(b); w.reset_arms()
    mo = Skills(w, 0, log=None); mo.clear_search = True
    name = next(n for n, v in w.where.items() if v == ("sq", sq))
    pan = np.asarray(w.kins[0].pan_xy, float)
    reach = round(float(np.linalg.norm(np.asarray(L.square_xy(sq), float) - pan)) * 1000)
    inner = inward(sq)
    out = hop(w, L, mo, name, inner, "out", sq, pan)
    back = hop(w, L, mo, name, sq, "back", sq, pan) if out["ok"] else None
    print("SB", json.dumps(dict(sq=sq, gap_mm=GAP * 1000, reach_mm=reach, out=out, back=back, passed=bool(out["ok"] and back and back["ok"]))), flush=True)
    del w, mo; gc.collect()
