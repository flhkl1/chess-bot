"""Headless check of the teleop game's control layer: a scripted 'player' (held stick inputs only, as the page sends them)
plays the first opening move: hover over the piece, descend, close, lift, carry, descend, open, lift. Asserts the game
scores it on the target square and that no other piece was knocked.

    cd ik_chess && python teleop_game/check_pick.py [--moves 2]
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import mujoco  # noqa: E402
from teleop_game.sim import CTRL_DT, TeleopSim  # noqa: E402


def mujoco_name(m, b):
    return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
from ik_chess import pieces as PC  # noqa: E402
from ik_chess.geometry import PIECE_NAMES  # noqa: E402


class Player:
    def __init__(self, sim):
        self.s, self.t = sim, 0.0
        self.grip = False

    def hold(self, mv=(0, 0, 0), slow=False, yaw=0.0, tilt=0.0, ticks=1):
        for _ in range(ticks):
            self.t += CTRL_DT
            self.s.set_input(dict(mv=list(mv), yaw=yaw, tilt=tilt, grip=self.grip, slow=slow), now=self.t)
            self.s.tick(now=self.t)
            self.bumps()

    def bumps(self):
        """Arm parts other than the jaw pads touching a piece (the collisions a player would see as knocks)."""
        s, m = self.s, self.s.m
        arm = getattr(self, "_arm", None)
        if arm is None:
            arm = self._arm = {b for b in range(m.nbody) if (mujoco_name(m, b) or "").startswith(s.rb["prefix"])}
            self.seen = set()
        for i in range(s.d.ncon):
            c = s.d.contact[i]
            for ga, gb in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                ba, bb = int(m.geom_bodyid[ga]), int(m.geom_bodyid[gb])
                if ba in arm and bb in s.body_piece:
                    if ga not in s.jaw_geoms:
                        self.seen.add((mujoco_name(m, ba), s.body_piece[bb]))
                    elif getattr(self, "watch", None) == s.body_piece[bb] and len(self.first) < 4 and ga not in {f[0] for f in self.first}:
                        Rg = s.d.xmat[s.rb["gbody"]].reshape(3, 3)
                        loc = Rg.T @ (c.pos - s.d.xpos[s.rb["gbody"]])
                        rel = c.pos - s.d.xpos[bb]
                        self.first.append((int(ga), mujoco_name(m, ba), np.round(loc * 1000, 1), np.round(rel * 1000, 1), round(s.gcmd, 3)))

    def go(self, p, tol=0.0012, max_s=12.0, slow_within=0.02):
        """Push the stick toward p (a P-controller on the held input) until the target is within tol."""
        p = np.asarray(p, float)
        for _ in range(int(max_s / CTRL_DT)):
            e = p - self.s.target_p
            n = float(np.linalg.norm(e))
            if n < tol:
                return True
            slow = n < slow_within
            v = 0.03 if slow else 0.12
            mv = e / max(n, 1e-9) * min(1.0, n / (v * CTRL_DT * 3))
            self.hold(mv=mv, slow=slow)
            if not self.s.reach_ok:
                print(f"  out of reach at {np.round(self.s.target_p, 4)} heading to {np.round(p, 4)}")
                return False
        print(f"  did not reach {np.round(p, 4)}: target {np.round(self.s.target_p, 4)}")
        return False

    def settle(self, s=0.6):
        self.hold(ticks=int(s / CTRL_DT))


def piece_height(sim, name):
    letter = name.split("_")[1]
    pts = PC.profile_points(PIECE_NAMES[letter], sim.L.piece_scale, sim.L.piece_set)
    return max(z for z, r in pts)


def play_move(sim, pl, i):
    cur = sim.game["cur"]
    frm, to, piece = cur["frm"], cur["to"], cur["piece"]
    h = piece_height(sim, piece)
    top = sim.board_top
    grasp_z = top + max(0.45 * h, sim.z_min - top + 0.001)
    hover_z = top + h + 0.05
    a, b = sim.sq[frm], sim.sq[to]
    print(f"move {i}: {cur['uci']} ({piece}, {h * 1000:.1f} mm tall), grasp at {1000 * (grasp_z - top):.1f} mm, z_min {1000 * (sim.z_min - top):.1f} mm")
    t0 = time.perf_counter()
    pl.watch, pl.first = piece, []
    ok = pl.go([a[0], a[1], hover_z]) and pl.go([a[0], a[1], grasp_z])
    print(f"  first gripper contacts with {piece} (geom, body, point in gripper frame mm, point rel. piece mm, grip cmd): {pl.first}")
    R = sim.d.xmat[sim.rb["gbody"]].reshape(3, 3)
    print(f"  gripper z axis {np.round(R[:, 2], 3)}; arm q (deg) {np.round(np.degrees(sim.d.qpos[sim.qa[:5]]), 1)} vs command {np.round(np.degrees(sim.qcmd), 1)}")
    pl.settle(0.3)
    pl.first = []
    pl.grip = True
    pl.settle(0.8)
    print(f"  contacts while closing: {pl.first}")
    held = sim.holding()
    bid = sim.piece_body[piece]

    def where(tag):
        p = sim.d.xpos[bid]
        print(f"  {tag}: piece at {np.round(p * 1000, 1)} mm (from {frm} {np.round(np.linalg.norm(p[:2] - a) * 1000, 1)} mm, to {to} "
              f"{np.round(np.linalg.norm(p[:2] - b) * 1000, 1)} mm), tcp {np.round(sim.tcp() * 1000, 1)}, holding {sim.holding()}, grip cmd {sim.gcmd:.3f}")
        if pl.seen:
            print(f"    arm parts (not the pads) touched: {sorted(pl.seen)}")
            pl.seen.clear()
    where("closed")
    ok = ok and pl.go([a[0], a[1], hover_z])
    where("lifted")
    ok = ok and pl.go([b[0], b[1], hover_z])
    where("carried")
    ok = ok and pl.go([b[0], b[1], grasp_z + 0.002])
    pl.settle(0.3)
    where("lowered")
    pl.grip = False
    pl.settle(0.8)
    where("released")
    ok = ok and pl.go([b[0], b[1], hover_z])
    pl.settle(0.8)
    where("cleared")
    print(f"  game: settle {sim.game['settle']:.2f}, knocked {sorted(sim.game['knocked'])}")
    res = sim.game["results"][-1] if sim.game["results"] else None
    print(f"  path ok {ok}, holding was {held}, result {res}, msg '{sim.game['msg']}', cpu {time.perf_counter() - t0:.1f} s")
    return ok, held, res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--moves", type=int, default=2)
    a = ap.parse_args()
    t0 = time.perf_counter()
    sim = TeleopSim()
    print(f"built in {time.perf_counter() - t0:.1f} s; board top {sim.board_top * 1000:.1f} mm; open {sim.g_open:.3f} rad; grip point {sim.grip_off[0] * 1000:.1f} mm off the fixed pad; z_min {1000 * (sim.z_min - sim.board_top):.1f} mm above the board")
    t = time.perf_counter()
    for _ in range(200):
        sim.solve(sim.target_p + np.array([0.001, 0, 0]), sim.target_yaw, sim.target_tilt, sim.q_target, iters=10)
    print(f"one seeded IK solve: {(time.perf_counter() - t) / 200 * 1000:.2f} ms")
    t = time.perf_counter()
    for _ in range(100):
        sim.tick(now=-1.0)
    print(f"one control tick (5 physics steps, idle): {(time.perf_counter() - t) / 100 * 1000:.2f} ms")
    pl = Player(sim)
    fails = []
    for i in range(a.moves):
        ok, held, res = play_move(sim, pl, i)
        if not (ok and held and res and not res.get("skipped") and res["knocks"] == 0 and res["err_mm"] <= 12):
            fails.append(i)
    print(f"glitches {sim.glitches}; score {sim.game['score']}; results {sim.game['results']}")
    print("PASS" if not fails else f"FAIL moves {fails}")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
