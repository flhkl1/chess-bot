"""Where does the long arm's wrist roll swing? (#422) Plays moves with the real planner (oracle mode, long arm, 57 mm board, pan axis 100 mm, white robot) and logs, per phase, the roll (deg) of the planned joints:
every grasp / put-down plan (chosen jaw heading, tilt, roll at the column top and at the grasp), every Motion.travel (roll at the start and end, the heading sweep asked for, and which of its two directions ik_path succeeded in), the roll range of the executed stream.
usage: roll_trace.py MOVE [MOVE...]   MOVE one of: e2e4 g1f3 O-O O-O-O a1a4 a1xa8 h1h4 h1xh8 e4xd5 (positions are built in the script)"""
import json
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts")]
import chess  # noqa: E402
import numpy as np  # noqa: E402

import matrix_check as MC  # noqa: E402
import scorecard as SC  # noqa: E402
from ik_chess import arm as A  # noqa: E402
from ik_chess import motion as M  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402
from simtest import trace as T  # noqa: E402

POS = {   # name: (fen, uci)
    "e2e4": (chess.STARTING_FEN, "e2e4"),
    "g1f3": (chess.STARTING_FEN, "g1f3"),
    "O-O": ("r3k2r/pppq1ppp/2npbn2/2b1p3/2B1P3/2NPBN2/PPPQ1PPP/R3K2R w KQkq - 0 1", "e1g1"),
    "O-O-O": ("r3k2r/pppq1ppp/2npbn2/2b1p3/2B1P3/2NPBN2/PPPQ1PPP/R3K2R w KQkq - 0 1", "e1c1"),
    "a1a4": ("rnbqkbnr/pppppppp/8/8/8/8/1PPPPPPP/RNBQKBNR w KQkq - 0 1", "a1a4"),
    "a1xa8": ("r3kbnr/1ppppppp/8/8/8/8/1PPPPPPP/RNBQKBNR w KQk - 0 1", "a1a8"),
    "h1h4": ("rnbqkbnr/pppppppp/8/8/8/8/PPPPPPP1/RNBQKBNR w KQkq - 0 1", "h1h4"),
    "h1xh8": ("rnbqkbn1/ppppppp1/8/8/8/8/PPPPPPP1/RNBQKBNR w KQq - 0 1", "h1h8"),
    "e4xd5": ("rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2", "e4d5"),
}
deg = np.degrees
if os.environ.get("ROLL_LIMIT_DEG"):          # the real arm's cable budget (Jack's 97ef581f: table picks keep the roll inside +-95 deg): narrow the planner's roll window like the runner's wrist_roll_max_deg
    A.LO[4], A.HI[4] = -np.deg2rad(float(os.environ["ROLL_LIMIT_DEG"])), np.deg2rad(float(os.environ["ROLL_LIMIT_DEG"]))


def roll_of(q):
    return float(deg(np.asarray(q, float)[4]))


def head_of(kin, q):
    j = kin.tilt_yaw(np.asarray(q, float)[:5])[2]
    return float(deg(np.arctan2(j[1], j[0])))


def one(name):
    fen, uci = POS[name]
    pset = MC.resolve_set("measured")
    L = SC.make_layout("long", "b57", pset, SC.NEAR_GAP[("long", "b57")], SC.RISER_MM[("long", "b57")] * 1e-3, "team")
    w = SimWorld(L, seed=1, arm=MC.ARMS["long"], offset_frac=0.0, knight_tidy=True)
    b = chess.Board(fen)
    w.setup(b)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    for m in mos:
        m.tilts = tuple(t for t in m.tilts if abs(t) <= 15.0)
    ev = []

    def log(kind, mo, **kw):
        ev.append(dict(kind=kind, t=round(float(mo.srv.t), 2), **kw))

    oplan, oplace, otravel, oik = M.Motion._plan_descent_contract, Skills._plan_place_yaws, M.Motion.travel, M.Motion.ik_path

    def plan_descent(self, name_, c_xy, q_seed, z_top, held_check=None):
        p = oplan(self, name_, c_xy, q_seed, z_top, held_check)
        if p is not None:
            log("grasp plan", self, piece=name_, yaw_deg=round(float(deg(p["yaw"])), 1), tilt=p["tilt"], roll_top=round(roll_of(p["qs"][0]), 1), roll_grasp=round(roll_of(p["qs"][-1]), 1), roll_now=round(roll_of(self.q_now()), 1))
        return p
    M.Motion._plan_descent_contract = plan_descent

    def plan_place(self, target_xy, q_seed, yaws):
        p = oplace(self, target_xy, q_seed, yaws)
        if p is not None:
            log("put-down plan", self, yaw_deg=round(float(deg(p["yaw"])), 1), tilt=p["tilt"], roll_top=round(roll_of(p["qs"][0]), 1), roll_place=round(roll_of(p["qs"][-1]), 1), roll_now=round(roll_of(self.q_now()), 1))
        return p
    Skills._plan_place_yaws = plan_place
    state = {}

    def travel(self, p_dst, yaw_j, tilt, g, z_travel_rel, held=None, rel=None, label="travel", q_goal=None, **kw):
        qn = self.q_now()
        state["rec"] = dict(label=label, roll_start=round(roll_of(qn), 1), heading_start=round(head_of(self.kin, qn), 1), yaw_goal=round(float(deg(yaw_j)), 1), tries=[])
        try:
            out = otravel(self, p_dst, yaw_j, tilt, g, z_travel_rel, held=held, rel=rel, label=label, q_goal=q_goal, **kw)
            state["rec"]["roll_end"] = round(roll_of(out[-1]), 1)
            state["rec"]["roll_min_max"] = [round(float(deg(np.min([q[4] for q in out]))), 1), round(float(deg(np.max([q[4] for q in out]))), 1)]
            return out
        except Exception as e:
            state["rec"]["failed"] = str(e)[:80]
            raise
        finally:
            log("travel", self, **state["rec"])
    M.Motion.travel = travel

    def ik_path(self, pts, yaws, tilts, q_seed, adapt=False):
        r = oik(self, pts, yaws, tilts, q_seed, adapt)
        rec = state.get("rec")
        if rec is not None and adapt and len(pts) > 5 and len(yaws) == len(pts):
            sweep = float(deg(yaws[-1] - yaws[0]))
            rec["tries"].append((round(sweep, 1), "ok" if r is not None else "none", None if r is None else round(float(deg(max(q[4] for q in r) - min(q[4] for q in r))), 1)))
        return r
    M.Motion.ik_path = ik_path
    pl = Player(w, mos, "oracle")
    pl.reset(b)
    tr = T.attach(w, mos, 3, pl)
    r = pl.play(b, chess.Move.from_uci(uci))
    a = tr.arrays()
    rk = int(np.bincount(a["arm"]).argmax()) if len(a["arm"]) else 0
    qc = a["q_cmd"][a["arm"] == rk][:, 4]
    res = dict(move=name, ok=bool(r.ok), why=str(getattr(r, "why", ""))[:100], roll_stream_deg=[round(float(deg(qc.min())), 1), round(float(deg(qc.max())), 1)], peak_to_peak=round(float(deg(qc.max() - qc.min())), 1),
               roll_stops_deg=[round(float(deg(A.LO[4])), 1), round(float(deg(A.HI[4])), 1)], events=ev)
    M.Motion._plan_descent_contract, Skills._plan_place_yaws, M.Motion.travel, M.Motion.ik_path = oplan, oplace, otravel, oik
    return res


out = []
for nm in sys.argv[1:]:
    r = one(nm)
    out.append(r)
    print(f"=== {nm}: ok {r['ok']} {r['why']} | roll stream {r['roll_stream_deg']} deg, peak to peak {r['peak_to_peak']} (stops {r['roll_stops_deg']})", flush=True)
    for e in r["events"]:
        print("   ", json.dumps(e), flush=True)
json.dump(out, open(os.path.expanduser("~/.cache/claude-scratch/mcache/roll_trace_" + "_".join(sys.argv[1:]).replace("-", "") + ".json"), "w"), indent=1)
