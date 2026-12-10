"""#597: the EXECUTED path's clearance under LeRobot's goal clamp, next to the planned path's (an experiment, not a test).

Per move: the fast plan on the long rig's own config (calib/ik_real_long.json, the wooden set, the 42 mm board) goes through the REAL Session and
Replayer (sag compensation, trims, settles, guards, control_hz 60) against a servo plant (RigPlant: the 6 deg goal clamp, P-load, gravity, static
friction, a tracked speed). The plant's constants come from ONE rig number (12-07 g1: 4.2 deg stuck at 44 % load), not from a fit on the long arm at
P32/D64, so the numbers say "if the arm behaves like this", not "the arm does this".

For every clearance block the planner checked (pick rows, place rows), the clearance is recomputed at EVERY tick (no conservative advancement) on the
planned rows and on the executed (measured) joints of the ticks that belong to the block, arm and carried piece, with the twin's pieces as the
planner had them. One JSON line per (move, variant): min clearance planned vs executed (non-flat pairs and board / floor), the worst tick and pair,
peak per-joint lag, the planned and the executed duration.

  cd ik_chess && python -m real.exec_sim --workers 6 --out OUT.jsonl [--only e7e5,d1e2] [--variants off,on]
Run it under dibs (docs: RULES "Local compute for experiments"). Each worker has its own TMPDIR (the mesh cache race)."""
import argparse
import json
import os
import sys
import time
import traceback
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]      # ik_chess/real/exec_sim.py -> the repo root
FEN_A = "rnb1kb1r/ppp1pppp/3q4/3p4/2n5/8/PPPPPPPP/RNBQKBNR b - - 0 1"         # fastmerge's assumed position for tonight's twin moves
FEN_B = "rnbqkb1r/ppp1pppp/8/3p4/2n5/8/PPPPPPPP/RNBQKBNR b - - 0 1"           # the queen back on d8 for f8d6
OPEN_W = "r1bqk2r/pppp1ppp/2n2n2/2b1p3/2B1P3/3P1N2/PPP2PPP/RNBQK2R w KQkq - 0 5"
MOVES = [
    ("e7e5", FEN_A), ("h8h6", FEN_A), ("d5d7", FEN_A), ("b8c6", FEN_A), ("f8d6", FEN_B),
    ("d1e2", "rnbqkbnr/ppp2ppp/3p4/4p3/4P3/5N2/PPPP1PPP/RNBQKB1R w KQkq - 0 3"),
    ("e1g1", OPEN_W),
    ("d8f6", "rnbqkbnr/ppp2ppp/3p4/4p3/4P3/5N2/PPPPQPPP/RNB1KB1R b KQkq - 1 3"),
    ("f8c5", "rnbqkbnr/pppp1ppp/8/4p3/4P3/5N2/PPPP1PPP/RNBQKB1R b KQkq - 1 2"),
]
def _twin_moves():
    """The 12 pick-and-places Jack ran on the twin on 12-08 (#439), in fastmerge's assumed position: each from the position with the piece on its source."""
    import chess
    steps = [("c4f6", []), ("f6g8", [("c4", "f6")]), ("b8c6", []), ("c6b8", [("b8", "c6")]), ("e7e5", []), ("e5e7", [("e7", "e5")]),
             ("h8h6", []), ("h6h8", [("h8", "h6")]), ("d6d8", []), ("f8d6", None), ("d5d7", []), ("d6e5", [])]
    out = []
    for uci, pre in steps:
        fen = FEN_B if pre is None else FEN_A
        b = chess.Board(fen)
        for a, c in (pre or []):
            b.set_piece_at(chess.parse_square(c), b.piece_at(chess.parse_square(a)))
            b.remove_piece_at(chess.parse_square(a))
        out.append((uci, b.fen()))
    return out


KPD = 10.5            # % of max load per deg of servo error at P32
STICK = {0: 10.0, 1: 24.0, 2: 24.0, 3: 24.0, 4: 10.0}      # % load of static friction per joint (lift / elbow / flex: g1's 24)
VTRACK_DPS = 45.0     # deg/s a joint follows at the clamp
CLAMP_DEG = 6.0
SWITCHES = {"hover_settle_ticks": 150, "trim_load_per_deg": 10.5, "fast_column_dps": 12.0}


def _init():
    import atexit
    import shutil
    import tempfile
    d = tempfile.mkdtemp(prefix=f"exec_sim_{os.getpid()}_")                          # its own mesh cache: workers sharing one race on it
    os.environ["TMPDIR"] = tempfile.tempdir = d
    atexit.register(shutil.rmtree, d, True)
    os.environ.setdefault("MUJOCO_GL", "egl")


def run_one(job):
    uci, fen, variant = job
    t_start = time.time()
    try:
        return _run_one(uci, fen, variant)
    except Exception as e:      # noqa: BLE001
        return dict(move=uci, variant=variant, error=f"{type(e).__name__}: {e}", tb=traceback.format_exc()[-1500:], wall_s=round(time.time() - t_start, 1))


def _run_one(uci, fen, variant):
    os.chdir(ROOT)
    sys.path.insert(0, str(ROOT / "ik_chess"))
    import chess
    import numpy as np
    from real import fastmove as FM
    from real.boardlayout import load_model
    from real.config import Config
    from real.driver import MockDriver
    from real.session import FULL, Session

    cfg = Config.load(str(ROOT / "calib" / "ik_real_long.json"))
    setup = dict(cfg.setup or {})
    for k in SWITCHES:
        setup.pop(k, None)
    if variant.startswith("on"):                          # "on", or "onF6" = on with a 6 mm planned-clearance floor
        setup.update(SWITCHES)
        if "F" in variant:
            setup["fast_clearance_floor_mm"] = float(variant.split("F")[1])
    cfg.setup = setup
    cfg.stall_guard_mm = float(os.environ.get("FG_STALL_MM", "0"))      # 0: measure the whole path (the rig's 40 mm guard would stop the run where it trips)
    gain = np.asarray(cfg.sag_gain_rad_per_nm, float)

    class RigPlant(MockDriver):
        """Measured = per joint: goal = present + clip(command - present, +-clamp); load = KPD * (goal - present); the joint moves only when that
        load beats the gravity load it must hold (KPD x the droop the sag gains describe) by more than its static friction, at most VTRACK."""
        DT = 1.0 / 60.0

        def __init__(self):
            super().__init__(np.zeros(6), lag=1.0)
            self.tw = None
            self.pinch = None
            self.load = np.zeros(6)

        def hold_load(self, q5):
            tau = np.asarray(self.tw.sag.gravity_torque(q5), float)[:5]
            return KPD * np.degrees(gain[:5] * tau)

        def send_q(self, q6):
            q6 = np.asarray(q6, float)
            self.sent.append(q6.copy())
            q = self.q.copy()
            e = np.degrees(np.clip(q6[:5] - q[:5], -np.radians(CLAMP_DEG), np.radians(CLAMP_DEG)))
            load = KPD * e
            net = load - self.hold_load(q[:5])
            stick = np.array([STICK[j] for j in range(5)])
            move = np.abs(net) > stick
            dq = np.radians((np.abs(net) - stick) / KPD)
            q[:5] += np.where(move, np.sign(net) * np.minimum(dq, np.radians(VTRACK_DPS) * self.DT), 0.0)
            q[5] = q6[5] if self.pinch is None else max(q6[5], self.pinch)
            self.load = np.r_[load, 0.0]
            self.q = q

        def read_load(self):
            return self.load

    bm = load_model(cfg.board_model)
    plant = RigPlant()
    clock = [0.0]
    s = Session(cfg, bm, mode=FULL, driver=plant, sleep=lambda x: clock.__setitem__(0, clock[0] + x), out=lambda *a, **k: None)
    s.replayer.sleep = lambda x: clock.__setitem__(0, clock[0] + x)
    s.replayer.clock = lambda: clock[0]
    plant.tw = s.twin
    tw = s.twin
    FM.set_speeds(cfg)
    FM.PLAN_BUDGET_S = 120.0
    rest = np.asarray(tw.ready_q(), float).copy()
    rest[4] = 0.0
    plant.q, plant.cmd = rest.copy(), rest.copy()

    blocks = []
    orig_clear = FM._clear

    def rec_clear(tw_, rows, kinds, ign, held=None, rel=None):
        blocks.append(dict(rows=np.array(rows, float), kinds=list(kinds), ign=tuple(ign), held=held, rel=rel, moved=dict(tw_._moved)))
        return orig_clear(tw_, rows, kinds, ign, held=held, rel=rel)

    FM._clear = rec_clear
    board = chess.Board(fen)
    mv = chess.Move.from_uci(uci)
    t0 = time.time()
    try:
        plan = FM.plan(tw, board, mv, rest, cfg, q_end=rest, cap_s=None)
    except FM.FastPlanError as e:
        FM._clear = orig_clear
        return dict(move=uci, variant=variant, refused=str(e)[:400], plan_s=round(time.time() - t0, 1))
    finally:
        FM._clear = orig_clear
    plan_s = time.time() - t0
    if os.environ.get("FG_PLAN_ONLY"):
        return dict(move=uci, variant=variant, planned=True, plan_s=round(plan_s, 1), planned_motion_s=round(plan.duration_s, 2))
    traj = np.asarray(plan.traj, float)
    ck = plan.checkpoints
    plant.pinch = float(ck[0][1]) + FM.SQUEEZE if ck else None

    # which recorded block is which part of the final plan: the rows must be a contiguous slice of it
    mine = []
    for b in blocks:
        r = b["rows"]
        hit = np.flatnonzero(np.abs(traj[:, 0] - r[0, 0]) < 1e-12)
        for st in hit:
            if st + len(r) <= len(traj) and np.abs(traj[st:st + len(r)] - r).max() < 1e-12:
                mine.append((int(st), b))
                break

    samples = []     # (plan index, measured q6, planned q6)

    def hook(kind, arg):
        if kind == "tick":
            i, q, qm, _ph, _qs = arg
            samples.append((int(i), np.array(qm, float), np.array(q, float)))

    s.replayer.hooks.append(hook)
    abort = None
    t_ex = clock[0]
    try:
        s.execute(plan)
    except Exception as e:      # noqa: BLE001  (an abort is a result: the clearance is measured up to it)
        abort = f"{type(e).__name__}: {str(e)[:300]}"
    exec_s = clock[0] - t_ex

    cl = tw.mo.cl
    last_h = [(1.0, None)]
    orig_mount = cl._mount_dist

    def rec_mount(pd, B):                       # the planner lets the camera housing veto only inside 2 mm; here its distance is recorded at every tick
        r = orig_mount(pd, B)
        last_h[0] = r
        return r

    cl._mount_dist = rec_mount

    def worst(rows_q, ticks, b, label):
        """min clearance over the given joint poses -> dict: non-flat min (m, tick, pair), flat (board / floor) min."""
        best = dict(nonflat=(9.0, None, None), flat=(9.0, None, None), housing=(9.0, None, None))
        for q, k in zip(rows_q, ticks):
            kind = b["kinds"][k]
            if b["held"] is not None and kind == "carry":
                d, who = cl.min_dist(q, held=b["held"], rel=b["rel"], ignore=b["ign"], detail=True, held_seen=True)
            else:
                d, who = cl.min_dist(q, ignore=b["ign"], detail=True)
            flat = who is not None and any(x in ("board", "floor") for x in (who[2], who[3]))
            hd, hw = last_h[0]                                  # the wrist camera housing + bracket, whether or not it is the closest part
            if hd < best["housing"][0]:
                best["housing"] = (float(hd), int(k), None if hw is None else [str(x) for x in hw[:2]])
            key = "flat" if flat else "nonflat"
            if d < best[key][0]:
                best[key] = (float(d), int(k), None if who is None else [str(x) for x in who[2:4]])
        return best

    out_blocks = []
    for st, b in mine:
        n = len(b["rows"])
        tw._moved = dict(b["moved"])                  # the pieces the earlier jobs of the plan moved stand at their NEW poses for this block (#581)
        with FM._moved_at(tw):
            planned = worst(b["rows"], range(n), b, "plan")
            sel = [(i - st, qm) for i, qm, _ in samples if st <= i < st + n]
            executed = worst([qm for _, qm in sel], [k for k, _ in sel], b, "exec") if sel else None
        saved = {}
        out_blocks.append(dict(start=st, ticks=n, held=b["held"], planned=planned, executed=executed, samples=len(sel)))
        tw._moved = saved
    lag = np.zeros(5)
    lead_peak = 0.0
    for i, qm, q in samples:
        lag = np.maximum(lag, np.abs(qm[:5] - q[:5]))
    mins = {}
    for key in ("nonflat", "flat", "housing"):
        pv = [blk["planned"][key][0] for blk in out_blocks]
        ev = [blk["executed"][key][0] for blk in out_blocks if blk["executed"]]
        mins[key] = dict(planned_mm=round(1000 * min(pv), 2) if pv else None, executed_mm=round(1000 * min(ev), 2) if ev else None)
    worst_exec = None
    for blk in out_blocks:
        if blk["executed"]:
            d, k, who = blk["executed"]["nonflat"]
            if worst_exec is None or d < worst_exec[0]:
                worst_exec = (d, blk["start"] + (k or 0), who)
    diag = []
    if worst_exec is not None:                     # the joints and the tip at the worst executed tick: measured against the plan
        pi = worst_exec[1]
        for i, qm, q in samples:
            if abs(i - pi) <= 2:
                diag.append(dict(plan_tick=i, joint_err_deg=[round(float(np.degrees(x)), 2) for x in (qm[:5] - q[:5])],
                                 tip_err_mm=[round(1000 * float(x), 1) for x in (np.asarray(tw.tcp_of(qm[:5])) - np.asarray(tw.tcp_of(q[:5])))]))
    return dict(move=uci, variant=variant, fen=fen, diag=diag[:3], plan_s=round(plan_s, 1), planned_motion_s=round(plan.duration_s, 2), executed_s=round(exec_s, 2),
                abort=abort, clearance_mm=mins, worst_executed_nonflat=None if worst_exec is None else dict(mm=round(1000 * worst_exec[0], 2), plan_tick=worst_exec[1], pair=worst_exec[2]),
                peak_lag_deg=[round(float(np.degrees(x)), 1) for x in lag], blocks=[{k: v for k, v in b_.items()} for b_ in out_blocks], n_samples=len(samples))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--out", required=True)
    ap.add_argument("--only", default="")
    ap.add_argument("--variants", default="off,on")
    ap.add_argument("--set", default="main", help="main (the 9 moves) or twin (the 12 of 12-08)")
    a = ap.parse_args()
    only = {x for x in a.only.split(",") if x}
    jobs = [(u, f, v) for u, f in (MOVES if a.set == "main" else _twin_moves()) for v in a.variants.split(",") if not only or u in only]
    with ProcessPoolExecutor(a.workers, initializer=_init) as ex, open(a.out, "a") as fh:
        for r in ex.map(run_one, jobs):
            fh.write(json.dumps(r, default=str) + "\n")
            fh.flush()
            print(r.get("move"), r.get("variant"), r.get("refused", r.get("error", r.get("clearance_mm"))), flush=True)


if __name__ == "__main__":
    main()
