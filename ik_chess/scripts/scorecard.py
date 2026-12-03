"""Simulation robustness scorecard (issue #167, item 3). Design: https://github.com/flhkl1/chess-bot/issues/167 .
One run = one cell (arm x board x piece set) x seed x noise setting x game; one JSONL row per move, appended and flushed after every ply, so a run can be resumed (--resume skips the plies already done is NOT
supported: a finished (cell, seed, noise, game) key is skipped as a whole).

    python scorecard.py --arm long --board b57 --riser-mm 60 --set fide_c02 --game tour_k --seed 1 --out DIR [--noise pose,grasp] [--mu 0.5] [--max-plies N]
    python scorecard.py --list-cells                      the cells that fit (a set that does not fit a board is never run, never scaled)
    python scorecard.py --summarize DIR                   rows.jsonl -> cells.csv + SUMMARY.md

Truth vs belief (#170): the world (physics, pieces, metrics) is built from the TRUTH layout; the planners see a belief layout through ik_chess.belief.BeliefWorld (its own layout, kinematics and clearance model). Noise modes perturb the truth:
  pose   board centre moved by --pose-mm (default 4.5) in a random direction and yaw by +-1 deg;   grasp   +-6 mm uniform error on every commanded grasp height;   mu    jaw friction (--mu);
  tilt   the board plane is tilted by --tilt-deg (default 3) about a random horizontal axis in the TRUTH (physics, gravity, the arm's mount); the planner believes it flat. The truth and belief configs are recorded in full in every run's config (`truth_belief`).
Invariants are measured on the final stream: a hook on every 50 Hz control tick of the servos (what is actually sent to the physics), never on the waypoint plan.
Grasp heights: --grasp core (default: whatever the shipped planner picks) | matrix (matrix_check.py's chooser heights, overriding the planner).
Run from the repo root with PYTHONPATH= and MUJOCO_GL=osmesa; the tool refuses to run with an IK_* variable set (hidden global state)."""
import argparse
import csv
import hashlib
import json
import os
import subprocess
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path

import chess
import chess.pgn
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "src" / "robot"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import matrix_check as MC  # noqa: E402  (boards, arms, fit check, chooser heights)
from ik_chess import arm as A  # noqa: E402
from ik_chess.belief import BeliefWorld, describe_pair, with_tilt  # noqa: E402
from ik_chess.geometry import PIECE_SETS, PieceSetDoesNotFit, layout_for  # noqa: E402
from ik_chess.motion import Skills, radius_at  # noqa: E402
from ik_chess.player import Player, move_kind  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

RUN_BOARDS = ("team27", "b35", "b45", "b50", "b57")          # matrix_check.BOARDS also has the stock-arm band probes b30, b32 (not played)
GAMES = {"tour_k": ROOT / "ik_chess" / "games" / "tour_k.pgn", "tour_q": ROOT / "ik_chess" / "games" / "tour_q.pgn",
         "az": ROOT / "ik_chess" / "games" / "alphazero_stockfish8_2017_immortal_zugzwang.pgn",
         "promo": ROOT / "ik_chess" / "games" / "promo.pgn", "castle_k": ROOT / "ik_chess" / "games" / "castle_kingside.pgn", "castle_q": ROOT / "ik_chess" / "games" / "castle_queenside.pgn"}
# near gap (pan axis -> near board edge, m) per board, from the #146 placement study (long arm; the stock arm only has the team board)
NEAR_GAP = {("long", "team27"): 0.230, ("long", "b35"): 0.195, ("long", "b45"): 0.150, ("long", "b50"): 0.130, ("long", "b57"): 0.100, ("stock", "team27"): 0.080}
PLACEMENTS = {"recommended": 0.0675, "current": 0.1025}          # stock rig on the team board (#142): board 35 mm toward the arm (near edge 67.5 mm) vs the current placement (102.5 mm)
RISER_MM = {("stock", "team27"): 43.1, ("long", "b45"): 40.0, ("long", "b50"): 40.0, ("long", "b57"): 60.0}          # base height above the table; 5.5 mm (the base plate) elsewhere
GATE = dict(collision_mm=0.2, joint_limit_track_deg=3.0, release_dip_mm=0.6, neighbour_mm=5.0, displaced_mm=2.0, release_lift_dip_mm=0.1)
CLEAR_BINS_MM = (0.6, 2.0, 3.0, 5.0)         # per-move minimum neighbour distance is reported in these bins (< 0.6 is the planner's hard floor)
OWN_ENV = ("IK_WRIST_HW",)          # the one global the tool sets itself, from --wrist (recorded in every row); until the sim-config refactor (#167 item 5) the scene reads it from the environment
# one-move cases from a FEN, to test the ROBOT'S side only (the first move of a real game is white's, which a stock rig leaves to the human): rank-8 back-rank moves and far-corner promotions
CASES = {"rank8": [
    ("black O-O", "rnbqk2r/pppp1ppp/5n2/2b1p3/2B1P3/5N2/PPPP1PPP/RNBQK2R b KQkq - 5 4", "e8g8"),
    ("black O-O-O", "r3kbnr/pppqpppp/2npb3/8/3PP3/2N2N2/PPP1BPPP/R1BQK2R b KQkq - 2 6", "e8c8"),
    ("black Qd8-d6", "rnbqkbnr/ppp1pppp/8/3p4/3P4/8/PPP1PPPP/RNBQKBNR b KQkq - 0 2", "d8d6"),
    ("black Kxe8-side king e8-f8", "rnbqk2r/pppp1ppp/5n2/2b1p3/2B1P3/5N2/PPPP1PPP/RNBQ1RK1 b kq - 6 4", "e8f8")],
    "push": [("white e2-e4 (a clear path: the low carry's showcase)", "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1", "e2e4")],
    "knight_out": [("black g8-f6 from the start (a knight coming out from behind its pawns: a risky move, never carried low)", "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR b KQkq - 0 1", "g8f6")],
    "corners": [
    ("black a2-a1=Q (far corner)", "8/8/2k5/8/8/8/p7/4K3 b - - 0 1", "a2a1q"),
    ("black h2-h1=Q (far corner)", "8/8/2k5/8/8/8/7p/4K3 b - - 0 1", "h2h1q"),
    ("black b2xa1=Q (capture promotion)", "8/8/8/8/8/2k5/1p6/R3K3 b - - 0 1", "b2a1q"),
    ("black g2xh1=Q (capture promotion)", "8/8/8/8/8/2k5/6p1/4K2R b - - 0 1", "g2h1q")]}
PLAN_PHASES = ("plan", "travel", "ik", "no_")
GUARD_WORDS = ("refused", "guard", "slip", "torque", "tracking", "stall", "freeze")


def refuse_hidden_globals():
    bad = sorted(k for k in os.environ if k.startswith("IK_") and k not in OWN_ENV)
    if bad:
        raise SystemExit(f"refusing to run: IK_* environment variables set ({bad}); the scorecard config must be explicit")


def team_housing():
    """The team's MEASURED housing of their own camera (a global-shutter camera on Jack's mount): real/wrist_housing.py + setup.wrist_housing of calib/ik_real.json + the hand-eye."""
    from real.wrist_housing import housing_geoms
    spec = json.loads((ROOT / "calib" / "ik_real.json").read_text())["setup"]["wrist_housing"]
    return housing_geoms(ROOT / "calib" / "wrist_hand_eye.json", spec)


def default_wrist(arm):
    return "team"                     # Jack's global-shutter camera rides on the gripper of BOTH arms (the long arm reuses it unchanged): the measured housing is the default; official is a what-if


def make_layout(arm, board, pset, near_gap, riser_m, wrist="none"):
    b = MC.BOARDS[board]
    L = layout_for(b["square"], MC.ARMS[arm], two_robots=True, border=b["border"], piece_set=pset, near_gap=near_gap)      # PieceSetDoesNotFit if the set does not fit
    L = L.with_(hinge_gap=b["hinge"], board_thick=b["thick"], arm_raise=riser_m)
    return L.with_(wrist_geoms=team_housing()) if wrist == "team" else L


def fitting_cells():
    """Every (arm, board, set) that passes the fit check; stock only on the team board (the only one with a placement, #146)."""
    out = []
    names = ["measured"] + sorted(n for n in PIECE_SETS if not n.endswith("__abs") and not n.startswith("measured"))
    for arm in ("stock", "long"):
        for board in RUN_BOARDS:
            if arm == "stock" and board != "team27":
                continue
            for s in names:
                try:
                    pset = MC.resolve_set(s)
                    make_layout(arm, board, pset, NEAR_GAP[(arm, board)], RISER_MM.get((arm, board), 5.5) * 1e-3)       # the fit check does not depend on the wrist hardware
                    out.append((arm, board, s))
                except PieceSetDoesNotFit:
                    pass
    return out


TIP_RADIUS = 0.008          # m: a gripper or moving-jaw geom whose centre is within this of the TCP is a closed jaw TIP (measured on the long arm, dibs 8503: the four tip geoms are 1.0 to 7.7 mm from the TCP, the next one 8.7 mm and 15 mm)
MIN_CLEAR_M = 0.0006        # m: the planner's hard floor, never exempt


def tip_exempt(is_tip, in_press, dist, min_clear=MIN_CLEAR_M):
    """#358 (user decision 2026-12-02, "1) a."): ONLY the closed jaw TIP geoms may come closer than the 5 mm gate to the clock CASE, ONLY inside the press segment, never nearer than MIN_CLEAR (0.6 mm; a touching or
    sub-0.6 mm tip still counts). Every other geom pair keeps the full 5 mm, and the tip keeps it outside the press."""
    return bool(is_tip and in_press and dist >= min_clear)


PRESS_KINDS = ("press", "retreat")      # path kinds inside the press segment: the press and the deferred retreat of the put-down that is merged into the move to the button (Player.play clears `press_who` at the start of every move)


def button_exempt(body_name, press_who, kind="press"):
    """True only for the body of the button being pressed (`btn_w` for 'w') inside the press segment: Skills.press sets `press_who`, and the segment is the stretch where the planner's path kind is 'press' (the press
    itself, the deferred retreat merged into the move to the button and the lift off the button; the next move clears `press_who`)."""
    return press_who in ("w", "b") and kind in PRESS_KINDS and body_name == f"btn_{press_who}"


class Tap:
    """Per-control-tick monitor of the stream actually sent to the physics (the final smoothed stream)."""

    def __init__(self, w, mos):
        self.w, self.mos = w, mos
        self.m, self.d = w.m, w.d
        self.sha = [hashlib.sha1() for _ in mos]
        self.rb = [w.meta["robots"][k] for k in range(len(mos))]
        self.arm_body = {}
        for k in range(len(mos)):
            for b in range(self.m.nbody):
                nm = self.m.body(b).name
                if nm.startswith(f"r{k}_"):
                    self.arm_body[b] = k
        self.jaw_body = {b for b in self.arm_body if any(x in self.m.body(b).name for x in ("gripper", "moving_jaw"))}
        # camera / housing solids. The team's measured housing is added with contype 0 (MuJoCo's collision tree omits it: no contact is ever reported), the official hex-nut mount + module
        # collision geoms have contype 1 (contacts see them). Either way they are measured here with EXPLICIT signed distances (mj_geomDistance), never by contacts alone.
        self.piece_of = {int(w.bid[n]): n for n in w.names}
        self.hw = []
        for g in range(self.m.ngeom):
            nm = self.m.geom(g).name or ""
            if int(self.m.geom_bodyid[g]) in self.arm_body and ("wristmount_" in nm or ("wristhw_" in nm and not nm.endswith("_vis"))):
                self.hw.append(g)
        self.hw_set = set(self.hw)
        self.expect_hw = False                # run_game sets it when --wrist is team/official: a world without camera geoms must stop the run, never certify moves without the camera
        self.hw_info = dict(Counter((self.m.geom(g).name.rstrip("0123456789_c").split("_")[0] + ":contype" + str(int(self.m.geom_contype[g])) + "/aff" + str(int(self.m.geom_conaffinity[g]))) for g in self.hw))
        self.piece_geoms = {n: np.flatnonzero(self.m.geom_bodyid == w.bid[n]) for n in w.names}
        self.static_geoms = [g for g in range(self.m.ngeom) if int(self.m.geom_contype[g]) and int(self.m.geom_bodyid[g]) not in self.arm_body and int(self.m.geom_bodyid[g]) not in self.piece_of
                            ]
        self.piece_of = {int(w.bid[n]): n for n in w.names}
        self.jr = [[self.m.jnt_range[int(self.m.dof_jntid[v])] for v in r["vadr"][:5]] for r in self.rb]
        self.tick = 0
        self.prev_held = [None] * len(mos)
        self.win = [None] * len(mos)
        w.clock.hooks.append(self)
        self.begin_ply(set())

    def begin_ply(self, own):
        self.own = set(own)
        self.coll, self.jl, self.min_cl, self.bad_ticks = {}, {}, defaultdict(lambda: 1.0), 0
        self.lift_dips = []                                       # per release: TCP height lost after the jaw opened, until the jaw clears the piece top
        self.n_ticks = 0
        self.tip_log = []                                         # #358: every use of the closed-tip exemption at the press: (tick, geom, tip-to-clock-case clearance mm)
        self.where = {}                                           # per clearance category: where (tick, path kind, TCP height, arm geom, piece) the closest approach of the move happened
        self.max_tcp, self.max_held_tcp = 0.0, 0.0                # highest TCP above the board over the move / while a piece is in the hand (m): the carry height (#109)

    def __call__(self, srv):
        k = srv.k
        self.tick += 1
        self.n_ticks += 1
        qc = srv.q_cmd
        if qc is not None:
            self.sha[k].update(np.asarray(qc, np.float64).tobytes())
            q = srv.q()
            for i in range(5):
                lo, hi = self.jr[k][i]
                if qc[i] < lo - 1e-6 or qc[i] > hi + 1e-6:
                    self.jl[(k, i, "cmd")] = max(self.jl.get((k, i, "cmd"), 0.0), float(max(lo - qc[i], qc[i] - hi)))
                if abs(qc[i] - q[i]) > np.deg2rad(GATE["joint_limit_track_deg"]) and (q[i] < lo + np.deg2rad(0.5) or q[i] > hi - np.deg2rad(0.5)):
                    self.jl[(k, i, "stop")] = max(self.jl.get((k, i, "stop"), 0.0), float(abs(qc[i] - q[i])))
        self._release_lift(k, srv)
        d, m = self.d, self.m
        z_ = float(d.site_xpos[self.rb[k]["site"]][2]) - float(self.w.L.board_top)
        self.max_tcp = max(self.max_tcp, z_)
        if self.mos[k].held is not None:
            self.max_held_tcp = max(self.max_held_tcp, z_)
        for c in range(d.ncon):
            con = d.contact[c]
            if con.dist > -GATE["collision_mm"] / 1000.0:
                continue
            b1, b2 = int(m.geom_bodyid[con.geom1]), int(m.geom_bodyid[con.geom2])
            for a, o in ((b1, b2), (b2, b1)):
                if a not in self.arm_body or a == o:
                    continue
                if o in self.arm_body:
                    if self.arm_body[o] == self.arm_body[a]:
                        continue                                # self contact of one arm is the planner's own self-collision check, not scored here
                    cat = "arm_arm"
                elif o in self.piece_of:
                    ag = con.geom1 if int(m.geom_bodyid[con.geom1]) == a else con.geom2
                    if self.piece_of[o] in self.own and a in self.jaw_body and int(ag) not in self.hw_set:
                        continue                                # the jaws on the piece being moved (never the camera housing / mount, which must not touch the piece)
                    cat = "piece"
                else:
                    if self.btn_exempt(m.body(o).name, self.arm_body[a]):
                        continue                                # the button being pressed, while it is pressed (the arbiter checks the press); not a collision
                    cat = "board" if m.body(o).name == "board" else "clock" if m.body(o).name in ("clock", "btn_w", "btn_b") else "table" if o == 0 else "other"
                key = (cat, m.body(a).name, self.piece_of.get(o, m.body(o).name))
                self.coll[key] = max(self.coll.get(key, 0.0), float(-con.dist))
        if self.tick % 4 == 0:
            self._clearance(k)
        if self.hw and self.tick % 2 == 0:
            self._housing(k)

    def _release_lift(self, k, srv):
        """release_lift_dip: after a piece is let go (Skills.held -> None) the TCP must not go DOWN by more than release_lift_dip_mm until it has risen above the piece top."""
        held = self.mos[k].held
        z = float(self.d.site_xpos[self.rb[k]["site"]][2])
        if self.prev_held[k] is not None and held is None:
            typ = MC.TYPES[self.w.typ[self.prev_held[k]]]
            self.win[k] = dict(piece=self.prev_held[k], z0=z, zmin=z, top=float(self.w.L.piece_height(typ)), n=0)
        self.prev_held[k] = held
        wn = self.win[k]
        if wn is not None:
            wn["zmin"] = min(wn["zmin"], z)
            wn["n"] += 1
            if z - wn["z0"] > wn["top"] or wn["n"] > 150:        # cleared the piece top, or 3 s
                self.lift_dips.append(dict(piece=wn["piece"], dip_mm=round((wn["z0"] - wn["zmin"]) * 1000, 3), cleared=bool(z - wn["z0"] > wn["top"])))
                self.win[k] = None

    def _housing(self, k):
        """Explicit signed distances (m) from this arm's camera/housing geoms to every piece, the board/clock/other static geoms. dist < -collision_mm is a collision (counted with category housing_*);
        the minimum feeds min_clear (piece / board / clock / other) like any other arm geom. Candidates are pre-filtered by distance of the geom centre (a 0.2 m radius)."""
        import mujoco
        m, d = self.m, self.d
        fromto = np.zeros(6)
        for g in self.hw:
            if self.arm_body.get(int(m.geom_bodyid[g])) != k:
                continue
            c = d.geom_xpos[g]
            for n, gs in self.piece_geoms.items():
                if np.linalg.norm(d.xpos[self.w.bid[n]] - c) > 0.2:
                    continue
                for pg in gs:
                    dist = float(mujoco.mj_geomDistance(m, d, int(g), int(pg), 0.03, fromto))
                    if dist < self.min_cl["piece"]:
                        self._note("piece", dist, k, m.geom(g).name or "housing", n)
                    self.min_cl["piece"] = min(self.min_cl["piece"], dist)
                    if dist < -GATE["collision_mm"] / 1000.0:
                        key = ("housing_piece", m.geom(g).name, n)
                        self.coll[key] = max(self.coll.get(key, 0.0), -dist)
            for sg in self.static_geoms:
                dist = float(mujoco.mj_geomDistance(m, d, int(g), int(sg), 0.03, fromto))
                nm_ = m.body(m.geom_bodyid[sg]).name
                if self.btn_exempt(nm_, k):
                    continue
                cat = "board" if (nm_ == "board" and (m.geom(sg).name == "board_slab" or (m.geom(sg).name or "").startswith("tray"))) else "clock" if nm_ in ("clock", "btn_w", "btn_b") else "other"
                if cat in ("clock", "other") and dist < self.min_cl[cat]:
                    self._note(cat, dist, k, m.geom(g).name or "housing", f"{nm_}/{m.geom(sg).name}")
                self.min_cl[cat] = min(self.min_cl[cat], dist)
                if dist < -GATE["collision_mm"] / 1000.0:
                    key = ("housing_" + cat, m.geom(g).name, nm_)
                    self.coll[key] = max(self.coll.get(key, 0.0), -dist)

    def btn_exempt(self, body_name, k):
        """#358 (user decision 2026-12-01): the 5 mm / contact gates ignore ONLY the geom(s) of the clock button the arm is pressing, and ONLY while it is pressing it (Skills.press sets `press_who`).
        Every other part of the clock (the body, the other button) and every piece keeps the gate, during the press and outside it."""
        return button_exempt(body_name, getattr(self.mos[k], "press_who", None), getattr(self.mos[k], "_kind", None))

    def tip_use(self, pm, pd, a, k, dist):
        """True (and logged with the measured tip clearance) when arm geom `a` is a closed jaw tip, the arm is inside the press segment and `dist` is at least MIN_CLEAR: the 5 mm gate then ignores this pair."""
        mo = self.mos[k]
        in_press = getattr(mo, "press_who", None) is not None and getattr(mo, "_kind", None) == "press"
        if not in_press:
            return False
        bn = pm.body(pm.geom_bodyid[a]).name
        tcp = pd.site_xpos[self.rb[k]["site"]]
        is_tip = ("gripper" in bn or "moving_jaw" in bn) and float(np.linalg.norm(pd.geom_xpos[a] - tcp)) <= TIP_RADIUS
        if not tip_exempt(is_tip, in_press, dist):
            return False
        self.tip_log.append((self.n_ticks, int(a), round(dist * 1000, 3)))
        return True

    def _note(self, cat, dist, k, arm_geom, piece):
        mo = self.mos[k]
        z = float(self.d.site_xpos[self.rb[k]["site"]][2]) - float(self.w.L.board_top)
        self.where[cat] = dict(mm=round(dist * 1000, 2), tick=self.n_ticks, kind=getattr(mo, "_kind", "?"), held=mo.held, tcp_mm=round(z * 1000, 1), arm=arm_geom, piece=piece)

    def _clearance(self, k):
        """Smallest distance (m, capped at the 20 mm margin) of the arm and the held piece to non-target pieces / board surface / clock, on the live state."""
        import mujoco
        mo = self.mos[k]
        cl = mo.cl
        pd, pm = cl.pd, cl.pm
        pd.qpos[:] = self.d.qpos
        mujoco.mj_kinematics(pm, pd)
        mujoco.mj_collision(pm, pd)
        held = mo.held
        A_ = set(cl.arm_g.tolist())
        hg = set()
        if held is not None:
            hg = set(cl.piece_g[held].tolist())
            A_ |= hg
        ign = set(self.own) | ({held} if held else set())
        Bp = set()
        for n, gs in cl.piece_g.items():
            if n not in ign:
                Bp |= set(gs.tolist())
        c = pd.contact
        for i in range(pd.ncon):
            g1, g2 = int(c.geom1[i]), int(c.geom2[i])
            for a, o in ((g1, g2), (g2, g1)):
                if a not in A_:
                    continue
                dist = float(c.dist[i])
                if o in Bp:
                    cat = "piece"
                elif o in cl.surf_g:
                    if a in hg:
                        continue                                # the held piece resting on the board / tray is not a clearance violation
                    cat = "board"
                elif o in cl.static_g:
                    nm_ = pm.body(pm.geom_bodyid[o]).name
                    if self.btn_exempt(nm_, k):
                        continue
                    cat = "clock" if nm_ in ("clock", "btn_w", "btn_b") else "other"
                    if nm_ == "clock" and self.tip_use(pm, pd, a, k, dist):
                        continue                                # the closed jaw tip at the press: logged, exempt from the 5 mm only (see tip_exempt)
                else:
                    continue
                if dist < self.min_cl[cat]:
                    self.min_cl[cat] = dist
                    if cat == "piece":
                        self._note("piece", dist, k, pm.geom(a).name or pm.body(pm.geom_bodyid[a]).name, next((n for n, gs in cl.piece_g.items() if o in set(gs.tolist())), "?"))
                    elif cat in ("clock", "other"):          # #109: the neighbour gate counts the clock and the other statics too: say where those closest approaches happened as well
                        self._note(cat, dist, k, pm.geom(a).name or pm.body(pm.geom_bodyid[a]).name, f"{pm.body(pm.geom_bodyid[o]).name}/{pm.geom(o).name}")
        if cl.floor_g:
            fd = cl.floor_clear(pd)
            if fd < self.min_cl["floor"]:
                self.min_cl["floor"] = fd

    def end_ply(self):
        out = dict(collisions=[dict(cat=c, arm_body=a, other=o, depth_mm=round(v * 1000, 2)) for (c, a, o), v in sorted(self.coll.items())],
                   joint_limit=[dict(arm=k, joint=i, kind=kind, excess_deg=round(float(np.rad2deg(v)), 2)) for (k, i, kind), v in sorted(self.jl.items())],
                   min_clear_mm={c: round(v * 1000, 2) for c, v in self.min_cl.items()}, lift_dips=list(self.lift_dips), ticks=self.n_ticks, max_tcp_mm=round(self.max_tcp * 1000, 1), max_held_tcp_mm=round(self.max_held_tcp * 1000, 1), min_where=dict(self.where), tip_exemption=(dict(n=len(self.tip_log), min_mm=min(t[2] for t in self.tip_log), geoms=sorted({t[1] for t in self.tip_log})) if self.tip_log else None))
        return out


def load_game(name):
    g = chess.pgn.read_game(open(GAMES[name]))
    b = g.board()
    mv = list(g.mainline_moves())
    for m in mv:
        assert m in b.legal_moves, m
        b.push(m)
    return mv


SEVERE_FRAC = 0.18          # the offset-aware planner re-centres at the start of its own turn only a piece this far off (Player.adjust_frac); everything over the 10 % trigger is fixed right after the robot places it


def setup_planner(pl, w, a):
    """cb-rix3: wire one of the three pre-registered planners (docs/OFFSET_AWARE_PREREG.md) onto the Player. oracle: nothing (the physics' true poses, as before)."""
    from ik_chess.boardscan import NoiseScan, Percept, ScanPolicy
    sq_mm = w.L.square * 1000.0
    if a.planner == "oracle":
        return
    pl.scan_recentre = True
    if a.planner == "centres":
        pl.percept = Percept("centres")
    elif a.planner == "jadoube":
        pl.scan = NoiseScan(w, seed=a.seed)
        pl.percept = Percept("centres")
        pl.scan_policy = ScanPolicy(every_n_plies=1, square_mm=sq_mm, check_first_turn=True)
    elif a.planner == "offset":
        pl.scan = NoiseScan(w, seed=a.seed)
        pl.percept = Percept("scan", pl.scan, k_sigma=a.k_sigma)
        pl.scan_policy = ScanPolicy(every_n_plies=1, square_mm=sq_mm, trigger_frac=SEVERE_FRAC, check_first_turn=True)
        pl.verify_policy = ScanPolicy(square_mm=sq_mm)


def classify(res, attempts):
    """-> (outcome, phase-class) of one move."""
    if res.ok:
        return ("clean" if not attempts else "ok_retry"), ""
    ph = (res.phase or "").lower()
    why = (res.why or "").lower()
    if any(ph.startswith(p) for p in PLAN_PHASES):
        return "fail_plan", ph
    if any(x in why for x in GUARD_WORDS):
        return "fail_guard", ph
    return "fail_" + (ph or "unknown"), ph


def run_game(a):
    from ik_chess import motion as _motion
    if getattr(a, "low_carry", False):
        _motion.CARRY_CORRIDOR, _motion.CARRY_SLIDE = True, True
    if getattr(a, "no_low_carry", False) or getattr(a, "low_carry_at", None):          # the carry-off baseline (the low carry is the default since 2026-12-01); --low-carry-at N switches it on at ply N only
        _motion.CARRY_CORRIDOR, _motion.CARRY_SLIDE = False, False
    refuse_hidden_globals()
    wrist = a.wrist or default_wrist(a.arm)
    if wrist == "official":
        os.environ["IK_WRIST_HW"] = "1"
    else:
        os.environ.pop("IK_WRIST_HW", None)
    pset = MC.resolve_set(a.set)
    near = a.near_gap if a.near_gap is not None else NEAR_GAP[(a.arm, a.board)]
    if a.placement:
        near = PLACEMENTS[a.placement]
    riser = (a.riser_mm if a.riser_mm is not None else RISER_MM.get((a.arm, a.board), 5.5)) * 1e-3
    noise = [x for x in a.noise.split(",") if x]
    key = dict(**({"tilt_deg": a.tilt_deg} if "tilt" in noise else {}), arm=a.arm, board=a.board, riser_mm=round(riser * 1000, 1), set=a.set, game=a.game, seed=a.seed, noise=",".join(noise) or "none", mu=a.mu, grasp=a.grasp, wrist=wrist, near_gap_mm=round(near * 1000, 1), **({"planner": a.planner} if a.planner != "oracle" else {}), **({"k_sigma": a.k_sigma} if a.planner == "offset" else {}), **({"start_offsets": Path(a.start_offsets).name} if a.start_offsets else {}))
    rows_f = Path(a.out) / "rows.jsonl"
    rows_f.parent.mkdir(parents=True, exist_ok=True)
    if rows_f.exists() and any(json.loads(x).get("key") == key for x in rows_f.read_text().splitlines() if x):
        print("already done:", key)
        return
    cfg = dict(key=key, near_gap_m=near, retries=a.retries, adjust=False, offset_frac=a.offset, pose_mm=a.pose_mm, grasp_err_mm=a.grasp_err_mm, gate=GATE, code_sha=subprocess.run(
        ["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip(), argv=sys.argv)
    A.LO[3] += np.deg2rad(MC.WRIST_MARGIN_DEG)           # the wrist stays >= 3 deg inside the model's stop (the #146 hard requirement)
    A.HI[3] -= np.deg2rad(MC.WRIST_MARGIN_DEG)
    rng = np.random.default_rng([a.seed, 17])
    Lb = make_layout(a.arm, a.board, pset, near, riser, wrist)
    Lt = Lb
    if "pose" in noise:
        ang = rng.uniform(0, 2 * np.pi)
        dx, dy = a.pose_mm * 1e-3 * np.cos(ang), a.pose_mm * 1e-3 * np.sin(ang)
        Lt = Lb.with_(center=(Lb.center[0] + dx, Lb.center[1] + dy), yaw_deg=Lb.yaw_deg + float(rng.uniform(-1.0, 1.0)))
        cfg["pose_truth"] = dict(dx_mm=round(dx * 1000, 2), dy_mm=round(dy * 1000, 2), yaw_deg=round(Lt.yaw_deg - Lb.yaw_deg, 3))
    if "tilt" in noise:
        phi = rng.uniform(0, 2 * np.pi)
        rx, ry = a.tilt_deg * np.cos(phi), a.tilt_deg * np.sin(phi)
        Lt = with_tilt(Lt, rx, ry)
        cfg["tilt_truth_deg"] = dict(about_x=round(float(rx), 3), about_y=round(float(ry), 3))
    cfg["truth_belief"] = describe_pair(Lt, Lb)         # both configs in full, and belief - truth
    w = SimWorld(Lt, seed=a.seed, arm=MC.ARMS[a.arm], offset_frac=a.offset, knight_tidy=True, jaw_mu=a.mu)
    w.reset_arms()
    wb = BeliefWorld(w, Lb) if Lt is not Lb else w
    mos = [Skills(wb, k, log=(print if getattr(a, 'log', False) else None)) for k in range(2)]
    gh = MC.grasp_heights(Lb) if a.grasp == "matrix" else None
    gdraws, gerr = [], {}
    for mo in mos:
        mo.tilts = tuple(t for t in mo.tilts if abs(t) <= 15.0)
        _spec = mo.spec

        def spec(n, _s=_spec, _gh=gh):
            typ, g0, rg, hh = _s(n)
            g = _gh[typ]["height_m"] if _gh is not None else g0
            if "grasp" in noise:
                g_nom = g
                if n not in gerr:                                  # ONE error per piece per ply: the planner asks spec() for the same piece many times (candidates, neighbours), and a fresh draw per call made the
                    gerr[n] = float(rng.uniform(-a.grasp_err_mm, a.grasp_err_mm)) * 1e-3          # plan and its execution disagree about the height (and noised the neighbours' geometry differently each time)
                    gdraws.append(dict(piece=n, typ=typ, nominal_mm=round(g_nom * 1000, 2), err_mm=round(gerr[n] * 1000, 2)))        # what the noise did to each grasp height (diagnosing a noisy failure)
                g = max(0.008, g + gerr[n])
            return typ, g, radius_at(typ, g, Lb.piece_scale, Lb.piece_set), hh
        mo.spec = spec
    from ik_chess.vision import Refiner
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=a.seed))
    pl.adjust = False
    board = chess.Board()
    if a.start_offsets:
        w.offset_samples_mm = json.load(open(a.start_offsets))
    pl.reset(board)
    setup_planner(pl, w, a)
    from ik_chess.clock import ChessClock, TimeControl
    ChessClock(w, TimeControl(1500.0, 10.0))
    tap = Tap(w, mos)
    if wrist != "none" and not tap.hw:
        raise SystemExit(f"--wrist {wrist}: no camera/housing geoms found in the world (names tried: *wristmount_*, *wristhw_*); refusing to certify moves without the camera")
    segments = [(lab, chess.Board(fen), [chess.Move.from_uci(u)]) for lab, fen, u in CASES[a.game]] if a.game in CASES else [(None, chess.Board(), load_game(a.game)[:a.max_plies])]
    t0 = time.time()
    repro0 = (f"python ik_chess/scripts/scorecard.py --arm {a.arm} --board {a.board} --riser-mm {key['riser_mm']} --set {a.set} --game {a.game} --seed {a.seed}"
              + (f" --noise {','.join(noise)}" if noise else "") + f" --wrist {wrist}" + (f" --mu {a.mu}" if a.mu is not None else "") + f" --grasp {a.grasp}" + (f" --placement {a.placement}" if a.placement else f" --near-gap {near}"))
    ply_n = 0
    stop_all = False
    for seg_label, seg_board, moves in segments:
        if stop_all:
            break
        board = seg_board
        if seg_label is not None:
            pl.reset(board)
        for i, mv in enumerate(moves):
            if getattr(a, 'low_carry_at', None) and ply_n + 1 == a.low_carry_at:
                from ik_chess import motion as _motion            # #299: the identical-start-state comparison: carry OFF for every earlier ply (bit-identical to the OFF run), ON for this one ply
                _motion.CARRY_CORRIDOR, _motion.CARRY_SLIDE = True, True
            for m_ in mos:
                m_.carry_decisions = []
            san, kind = board.san(mv), move_kind(board, mv)
            own = {pl.sq2name.get(chess.square_name(mv.from_square))}
            if board.is_capture(mv):
                cap_sq = chess.square_name(mv.to_square if not board.is_en_passant(mv) else chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square)))
                own.add(pl.sq2name.get(cap_sq))
            if board.is_castling(mv):
                r = chess.square_rank(mv.from_square)
                kside = chess.square_file(mv.to_square) > chess.square_file(mv.from_square)
                own.add(pl.sq2name.get(chess.square_name(chess.square(7 if kside else 0, r))))
            tap.begin_ply({x for x in own if x})
            pl.on_adjust = lambda n_, _t=tap: _t.own.add(n_)
            gdraws.clear()
            gerr.clear()
            moved0 = {n: w.pos(n).copy() for n in w.names}
            res, nre = pl.play_with_retries(board, mv, a.retries)
            st = tap.end_ply()
            disp = []
            for n, p0 in moved0.items():
                if n in tap.own or n in getattr(pl, "recentred", ()):
                    continue
                dd = float(np.linalg.norm(w.pos(n)[:2] - p0[:2])) * 1000
                if dd > GATE["displaced_mm"] and n not in res.knocked:
                    disp.append(dict(piece=n, mm=round(dd, 1)))
            attempts = [x.get("failed") for x in pl.attempt_log if x.get("failed")]
            outcome, phase_cls = classify(res, attempts)
            viol = Counter()
            viol["collision"] = len(st["collisions"])
            viol["joint_limit"] = len(st["joint_limit"])
            mc = st["min_clear_mm"]
            viol["neighbour_clearance"] = int(mc.get("piece", 99) < GATE["neighbour_mm"]) + int(mc.get("clock", 99) < GATE["neighbour_mm"])
            viol["release_dip"] = int(mc.get("board", 99) < GATE["release_dip_mm"])
            viol["release_lift_dip"] = sum(1 for x in st["lift_dips"] if x["dip_mm"] > GATE["release_lift_dip_mm"])
            near = min(mc.get("piece", 99), mc.get("clock", 99), mc.get("other", 99))
            clear_bin = next((i for i, b in enumerate(CLEAR_BINS_MM) if near < b), len(CLEAR_BINS_MM))
            viol["guard_trip"] = sum(1 for x in attempts if any(wd in (x or "").lower() for wd in GUARD_WORDS)) + int(outcome == "fail_guard")
            viol["plan_failure"] = int(outcome == "fail_plan") + sum(1 for x in attempts if any((x or "").lower().startswith(p) for p in PLAN_PHASES))
            viol["displaced"] = len(disp) + len(res.knocked)
            if outcome in ("clean", "ok_retry") and sum(viol.values()) - viol["plan_failure"] - viol["guard_trip"] > 0:
                outcome = "ok_violation"
            ply_n += 1
            row = dict(key=key, case=seg_label, ply=ply_n, san=san, kind=kind, carry_plan=[d for m_ in mos for d in getattr(m_, 'carry_decisions', [])], outcome=outcome, ok=bool(res.ok), retries=nre, phase=res.phase, why=res.why, attempts=attempts,
                       violations=dict(viol), detail=dict(collisions=st["collisions"], joint_limit=st["joint_limit"], displaced=disp, knocked=list(res.knocked)),
                       min_clear_mm=mc, grasp_draws=list(gdraws), neighbour_min_mm=near, clear_bin=clear_bin, lift_dips=st["lift_dips"], max_tcp_mm=st["max_tcp_mm"], max_held_tcp_mm=st["max_held_tcp_mm"], min_where=st.get("min_where"), tip_exemption=st.get("tip_exemption"), err_mm=None if np.isnan(res.err_mm) else round(float(res.err_mm), 2), max_tilt=round(float(res.max_tilt), 1), sim_s=round(float(res.sim_s), 1), adjusts=[dict(sq=x.get("sq"), before_mm=x.get("err_before_mm"), after_mm=x.get("err_after_mm"), toppled=x.get("toppled"), bystanders=x.get("bystanders"), failed=x.get("failed")) for x in res.adjusts],
                       wall_s=round(time.time() - t0, 1), ticks=st["ticks"], repro=repro0 + f" --max-plies {i + 1}")
            if i == 0:
                cfg["wrist_geoms"] = tap.hw_info
                row["config"] = cfg
            with open(rows_f, "a") as f:
                f.write(json.dumps(row, default=float) + "\n")
            print(i + 1, san, kind, outcome, dict((k, v) for k, v in viol.items() if v), f"wall={time.time() - t0:.0f}s", *([f"tip exemption at the press: {st['tip_exemption']['n']} ticks, tip {st['tip_exemption']['min_mm']} mm from the clock case"] if st.get("tip_exemption") else []), flush=True)
            if getattr(a, "low_carry_at", None) and ply_n >= a.low_carry_at:
                stop_all = True            # the same-start comparison needs the rows up to ply N only
                break
            if not res.ok:
                break
            board.push(mv)
    with open(rows_f, "a") as f:
        f.write(json.dumps(dict(key=key, ply=-1, outcome="game_end", plies_done=i + 1, completed=bool(res.ok and i + 1 == len(moves)), stream_sha1=[s.hexdigest() for s in tap.sha], wall_s=round(time.time() - t0, 1))) + "\n")


def load_rows(d):
    return [json.loads(x) for x in (Path(d) / "rows.jsonl").read_text().splitlines() if x]


def tie_ply(row):
    """#299 (user decision 2026-12-01): the planner judged every low-versus-normal carry choice of this ply a TIE (equal planned clearance to the planner's float noise, ik_chess.motion.TIE_EPS = 1 um): the low carry was chosen on the plan, and the executed clearance is only reported."""
    d = [x for x in (row.get("carry_plan") or []) if "low_mm" in x]
    return bool(d) and all(abs(x["low_mm"] - x["normal_mm"]) <= 1e-3 for x in d)


def compare_to_baseline(on_rows, off_rows, notes=None):
    """#299 relative gate: the same game, seed, arm and board played with the low carry ON against the carry-OFF baseline, ply by ply. A ply regresses when ON adds a violation the baseline did not have
    (more events in any class), fails where the baseline did not, or lowers any minimum clearance (pieces / board / clock / other / floor) below the baseline's. The absolute 5 mm gate is not touched here.
    Plies only one run reached are reported as not comparable (never as a pass). Returns (regressions, not_comparable) as lists of strings."""
    off = {r["ply"]: r for r in off_rows if r.get("ply", -1) > 0}
    bad, skipped = [], []
    for r in on_rows:
        if r.get("ply", -1) <= 0:
            continue
        b = off.get(r["ply"])
        if b is None:
            skipped.append(f"ply {r['ply']} {r.get('san')}: no baseline row")
            continue
        tag = f"ply {r['ply']} {r.get('san')}"
        if r["outcome"].startswith("fail") and not b["outcome"].startswith("fail"):
            bad.append(f"{tag}: fails ({r['outcome']}) where the baseline is {b['outcome']}")
        for cls, n in (r.get("violations") or {}).items():
            if n > (b.get("violations") or {}).get(cls, 0):
                bad.append(f"{tag}: {cls} {n} events against the baseline's {(b.get('violations') or {}).get(cls, 0)}")
        for cat, mm in (r.get("min_clear_mm") or {}).items():
            b_mm = (b.get("min_clear_mm") or {}).get(cat)
            if b_mm is not None and mm < b_mm - 1e-9:
                if tie_ply(r) and mm >= GATE["neighbour_mm"]:          # the plans tie: judged on the plan; the executed clearance is reported and must still pass the absolute 5 mm gate (and MIN_CLEAR, the violation counts above)
                    if notes is not None:
                        notes.append(f"{tag}: planned tie, executed clearance to {cat} {mm} mm against the baseline's {b_mm} mm, passes the {GATE['neighbour_mm']:g} mm gate")
                    continue
                w = (r.get("min_where") or {}).get(cat) or {}
                bad.append(f"{tag}: min clearance to {cat} {mm} mm against the baseline's {b_mm} mm (closest during '{w.get('kind', '?')}', arm {w.get('arm', '?')}, {w.get('piece', '?')})")
    return bad, skipped


def summarize(d):
    rows = [json.loads(x) for x in (Path(d) / "rows.jsonl").read_text().splitlines() if x]
    by = defaultdict(list)
    for r in rows:
        if r.get("ply", 0) > 0 and r["outcome"] != "unsupported_noise":
            by[tuple(r["key"].values())].append(r)
    hdr = list(rows[0]["key"].keys()) if rows else []
    vcls = ("collision", "joint_limit", "neighbour_clearance", "release_dip", "release_lift_dip", "guard_trip", "plan_failure", "displaced")
    nb = len(CLEAR_BINS_MM) + 1
    with open(Path(d) / "cells.csv", "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(hdr + ["moves", "clean_rate", "ok_rate", "clean", "ok_retry", "ok_violation", "failed"] + list(vcls) + ["min_neighbour_mm"] + [f"bin_lt_{b}mm" for b in CLEAR_BINS_MM] + ["bin_ge_5mm"])
        for k, rs in sorted(by.items(), key=str):
            c = Counter(r["outcome"] for r in rs)
            v = Counter()
            for r in rs:
                v.update(r.get("violations", {}))
            bins = Counter(r.get("clear_bin", nb - 1) for r in rs)
            wr.writerow(list(k) + [len(rs), round(c["clean"] / len(rs), 3), round(sum(r["ok"] for r in rs) / len(rs), 3), c["clean"], c["ok_retry"], c["ok_violation"], sum(x for o, x in c.items() if o.startswith("fail"))] +
                        [v[x] for x in vcls] + [min([r.get("neighbour_min_mm", 99) for r in rs] or [99])] + [bins[i] for i in range(nb)])
    allr = [r for rs in by.values() for r in rs]
    tot = Counter(r["outcome"] for r in allr)
    n = max(1, len(allr))
    unsup = sum(1 for r in rows if r.get("outcome") == "unsupported_noise")
    lines = ["# Scorecard summary", f"{len(by)} runs, {len(allr)} moves ({unsup} runs unsupported: board tilt noise)", "",
             "## Headline (per move)",
             f"- **strict clean rate (first try, zero invariant violations): {tot['clean']}/{len(allr)} = {100 * tot['clean'] / n:.1f} %**",
             f"- ok rate (including retries): {sum(r['ok'] for r in allr)}/{len(allr)} = {100 * sum(r['ok'] for r in allr) / n:.1f} %",
             f"- ok after a retry (ok_retry): {tot['ok_retry']};  ok with a violation (ok_violation): {tot['ok_violation']};  failed: {sum(x for o, x in tot.items() if o.startswith('fail'))}", "",
             "## Invariant violations (moves with at least one)"]
    for x in vcls:
        lines.append(f"- {x}: {sum(1 for r in allr if r.get('violations', {}).get(x, 0))} moves, {sum(r.get('violations', {}).get(x, 0) for r in allr)} events")
    bins = Counter(r.get("clear_bin", nb - 1) for r in allr)
    lines += ["", "## Per-move minimum neighbour distance (pieces, clock, other; the board surface is the release-dip check)"]
    lo = 0.0
    for i, b in enumerate(CLEAR_BINS_MM):
        lines.append(f"- {lo:g} to {b:g} mm: {bins[i]} moves" + ("   (below the planner's hard floor)" if i == 0 else ""))
        lo = b
    lines.append(f"- >= {CLEAR_BINS_MM[-1]:g} mm: {bins[nb - 1]} moves")
    classes = Counter()
    for r in allr:
        if r["outcome"].startswith("fail"):
            classes[(r["outcome"], r["kind"], (r.get("why") or "")[:70])] += 1
    lines += ["", "## Failure classes (outcome, move kind, why)"]
    lines += [f"- {n_}x {o} / {kd} / {wy}" for (o, kd, wy), n_ in classes.most_common(40)]
    (Path(d) / "SUMMARY.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", default="long")
    ap.add_argument("--board", default="b57")
    ap.add_argument("--riser-mm", type=float, default=None)
    ap.add_argument("--set", default="measured")
    ap.add_argument("--game", default="tour_k", choices=sorted(set(GAMES) | set(CASES)))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--noise", default="")
    ap.add_argument("--low-carry-at", type=int, default=None, help="#299: low carry ON for ply N only (OFF before it); run with --max-plies N and compare row N to the carry-off run: the same start state, so no divergence")
    ap.add_argument("--log", action="store_true", help="print the planner log (carry arcs tried, low arcs kept or refused)")
    ap.add_argument("--low-carry", action="store_true", help="#109: switch the corridor carry and the slide ON (they are the default since 2026-12-01)")
    ap.add_argument("--no-low-carry", action="store_true", help="#299: the carry-off baseline: the corridor carry and the slide OFF")
    ap.add_argument("--mu", type=float, default=None, help="jaw pad friction (default: the model's)")
    ap.add_argument("--pose-mm", type=float, default=4.5)
    ap.add_argument("--tilt-deg", type=float, default=3.0, help="board-plane tilt of the truth for --noise tilt (the planner believes the board flat)")
    ap.add_argument("--grasp-err-mm", type=float, default=6.0)
    ap.add_argument("--grasp", default="core", choices=("core", "matrix"), help="core: the grasp heights the shipped planner picks (int-156 core chooser); matrix: matrix_check's chooser heights")
    ap.add_argument("--wrist", default=None, choices=("none", "official", "team"), help="wrist camera hardware in the world: team (default) = the team's measured housing of their own global-shutter camera on both arms; official = hex-nut mount + 32x32 module (IK_WRIST_HW=1), a what-if")
    ap.add_argument("--near-gap", type=float, default=None)
    ap.add_argument("--placement", default=None, choices=sorted(PLACEMENTS))
    ap.add_argument("--offset", type=float, default=0.10, help="start scatter (fraction of a square)")
    ap.add_argument("--planner", default="oracle", choices=("oracle", "centres", "offset", "jadoube"), help="cb-rix3 (docs/OFFSET_AWARE_PREREG.md): what the planner believes about the pieces. oracle = the physics' true poses (the old behaviour, an upper bound); centres = every piece on its square centre; offset = scan estimates with sigma margins + a camera-verified, announced in-ply re-centre of what it placed; jadoube = scan and re-centre everything over the trigger at the start of every own turn, then assume centres")
    ap.add_argument("--k-sigma", type=float, default=2.0, help="cb-rix3: the offset planner's clearance margin = k x the scan's sigma (pre-registered k = 2; the smoke showed k = 2 leaves the stock board's corridors too tight, so k in {0, 1, 2} is a registered factor)")
    ap.add_argument("--start-offsets", default=None, help="cb-rix3: JSON list of [dx, dy] mm (the measured Nov 21 start offsets): bootstrap draws replace the uniform --offset scatter")
    ap.add_argument("--retries", type=int, default=3)
    ap.add_argument("--max-plies", type=int, default=999)
    ap.add_argument("--out", default="results/scorecard/run")
    ap.add_argument("--list-cells", action="store_true")
    ap.add_argument("--summarize", default=None)
    ap.add_argument("--compare", nargs=2, metavar=("ON_DIR", "OFF_DIR"), default=None, help="#299 relative gate: rows of a --low-carry run against the same run without it; exit 1 on any regression")
    a = ap.parse_args(argv)
    if a.compare:
        notes = []
        bad, skipped = compare_to_baseline(load_rows(a.compare[0]), load_rows(a.compare[1]), notes)
        print("\n".join(["REGRESSION " + x for x in bad] + ["not comparable: " + x for x in skipped] + ["note: " + x for x in notes]) or "no regression against the carry-off baseline")
        sys.exit(1 if bad else 0)
    if a.summarize:
        summarize(a.summarize)
    elif a.list_cells:
        for c in fitting_cells():
            print(*c)
    else:
        run_game(a)


if __name__ == "__main__":
    main()
