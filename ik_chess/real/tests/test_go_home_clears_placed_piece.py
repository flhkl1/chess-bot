"""#537: after a place, go_home must not dip the gripper onto the piece it has just put down (real long arm, 42 mm board, 2026-12-06: t09 knocked the pawn over, t06 nearly).

The start of every case is the COMMANDED pose at the "go home" plan of one of the 13 recorded placing hops (data/gohome_rig42.json, from the runner's joints.jsonl). The planner's way home
(`Twin.plan_go_home`, the entry the rig's runner uses) is measured by a check that does not depend on the planner's own clearance model: the gripper and wrist solids of the long arm (forward kinematics
of src/robot/arms/so101_long.xml, no simulator) are lowered by the sag the real arm shows at that reach (SAG_MM, the wrist loop's 13 mm over e5) and their distance to a 42 mm tall pawn column standing
where the arm let go of it must stay at least PREF_CLEAR the whole way. Two variants per hop: the pawn is on the board the planner is given, and it is NOT (the rig's loop moves the pawn with jogs, so the
runner's model did not have it: every logged "go home" clearance was the 50 mm cap).
Run from ik_chess/: python -m pytest real/tests/test_go_home_clears_placed_piece.py -q   (a Twin is about 1 GB: run it on GitHub, ci-run.yml). Table rows go to $OUT_DIR/gohome_table.csv."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import json
from pathlib import Path

import chess
import mujoco
import numpy as np
import pytest

from ik_chess.motion import PREF_CLEAR
from real.config import Config
from real.session import DRY, Session

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
DATA = json.loads((HERE / "data" / "gohome_rig42.json").read_text())
SAG_MM = 13.0              # the real arm hangs this far below its commanded pose over e5 (the wrist loop's own sag model; 9 mm over b7)
PAWN_H, PAWN_R = 0.042, 0.012       # the real pawn (loop log: "pawn height 42.0 mm"); base radius a little above the measured 9.4 mm of the 28 mm one
HOPS = sorted(DATA["hops"])


class _Arm:
    """The long arm's gripper + wrist solids (the wrist body and everything below it), forward kinematics only."""

    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path(str(ROOT / "src" / "robot" / "arms" / "so101_long.xml"))
        self.d = mujoco.MjData(self.m)
        j = lambda n: self.m.jnt_qposadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, n)]      # noqa: E731
        self.qa = [j(n) for n in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")]
        self.site = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, "gripperframe")
        wrist = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "wrist")
        sub = {wrist}
        for b in range(self.m.nbody):
            x = b
            while x > 0 and x not in sub:
                x = self.m.body_parentid[x]
            if x in sub:
                sub.add(b)
        self.geoms = [g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] in sub and self.m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and self.m.geom_contype[g] + self.m.geom_conaffinity[g] > 0]
        assert self.geoms, "no gripper/wrist collision meshes found"
        self.R = np.array([[0.0, -1, 0], [1, 0, 0], [0, 0, 1]])      # the scene mounts the arm base rotated +90 deg about z

    def points(self, q5):
        for a, v in zip(self.qa, q5):
            self.d.qpos[a] = v
        mujoco.mj_kinematics(self.m, self.d)
        P = []
        for g in self.geoms:
            mid = self.m.geom_dataid[g]
            V = self.m.mesh_vert[self.m.mesh_vertadr[mid]:self.m.mesh_vertadr[mid] + self.m.mesh_vertnum[mid]]
            P.append((self.d.geom_xpos[g] + V @ self.d.geom_xmat[g].reshape(3, 3).T) @ self.R.T)
        return np.vstack(P), self.R @ self.d.site_xpos[self.site]


def _column_clearance(P, c, r, z0, z1):
    """Smallest distance (m) of the points P to a vertical cylinder (axis xy c, radius r, from z0 to z1); negative inside."""
    rr = np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) - r
    zz = np.maximum(z0 - P[:, 2], P[:, 2] - z1)
    return float(np.where((rr > 0) & (zz > 0), np.hypot(rr, zz), np.maximum(rr, zz)).min())


@pytest.fixture(scope="module")
def rig(tmp_path_factory):
    d = tmp_path_factory.mktemp("gohome")
    prof = d / "piece_profiles.json"
    prof.write_text(json.dumps({"measured": DATA["profiles"]}))
    cfg = dict(DATA["config"])
    cfg["setup"] = dict(cfg["setup"], piece_profiles=str(prof))
    for k in ("workspace_xy_m",):
        cfg[k] = tuple(cfg[k])
    cfg["workspace_z_m"] = tuple(cfg["workspace_z_m"])
    cfg["joint_speed_dps"] = tuple(cfg["joint_speed_dps"])
    cfg["board_model"] = str(HERE / "data" / "board_model_long42.json")
    from real.boardlayout import load_model
    c = Config(**cfg)
    s = Session(c, load_model(c.board_model), DRY, out=lambda *a, **k: None)
    arm = _Arm()
    top = float(json.loads((HERE / "data" / "board_model_long42.json").read_text())["top_surface_z_mm"]) / 1000.0
    return s, arm, top


def _measure(arm, top, traj, pawn_xy):
    """(min clearance to the pawn column with the sag, lowest gripper point above the board, the TCP's lowest height above the board, TCP distance (mm) from the pawn there) along `traj`."""
    clr, low, tcp_low, dxy = 9.0, 9.0, 9.0, 0.0
    for q in traj:
        P, tcp = arm.points(np.asarray(q, float)[:5])
        P = P - np.array([0.0, 0.0, SAG_MM / 1000.0])
        clr = min(clr, _column_clearance(P, pawn_xy, PAWN_R, top, top + PAWN_H))
        low = min(low, float(P[:, 2].min()) - top)
        if tcp[2] - top < tcp_low:
            tcp_low, dxy = float(tcp[2] - top), float(np.hypot(*(tcp[:2] - pawn_xy)) * 1000)
    return clr, low, tcp_low, dxy


@pytest.mark.parametrize("pawn_in_model", [True, False], ids=["pawn_modelled", "pawn_absent_from_model"])
@pytest.mark.parametrize("hop", HOPS)
def test_go_home_keeps_clear_of_the_piece_just_placed(rig, hop, pawn_in_model):
    s, arm, top = rig
    h = DATA["hops"][hop]
    q0 = np.asarray(h["q_start"], float)
    board = chess.Board(None)
    if pawn_in_model:
        board.set_piece_at(chess.parse_square(h["place_square"]), chess.Piece(chess.PAWN, chess.BLACK))
    plan = s.twin.plan_go_home(q0, board)
    assert plan.ok, f"{hop}: go home failed: {plan.why}"
    pawn_xy = arm.points(q0[:5])[1][:2]          # the arm lets go of the pawn under the gripper: the TCP of the pose it starts home from
    clr, low, tcp_low, dxy = _measure(arm, top, plan.traj, pawn_xy)
    print(f"GOHOME_ROW {hop},{pawn_in_model},{1000 * clr:.1f},{1000 * low:.1f},{1000 * tcp_low:.1f},{dxy:.0f}")      # run with -s: the table of the PR
    out = os.environ.get("OUT_DIR")
    if out:
        Path(out).mkdir(parents=True, exist_ok=True)
        f = Path(out) / "gohome_table.csv"
        if not f.exists():
            f.write_text("hop,pawn_modelled,clearance_to_pawn_with_sag_mm,lowest_gripper_above_board_mm,lowest_tcp_above_board_mm,tcp_dxy_to_pawn_at_lowest_mm\n")
        with f.open("a") as fh:
            fh.write(f"{hop},{pawn_in_model},{1000 * clr:.1f},{1000 * low:.1f},{1000 * tcp_low:.1f},{dxy:.0f}\n")
    assert clr >= PREF_CLEAR, (f"{hop} (pawn {'modelled' if pawn_in_model else 'absent'}): the way home comes within {1000 * clr:.1f} mm of the 42 mm pawn just placed (with {SAG_MM:.0f} mm of sag), "
                               f"need {1000 * PREF_CLEAR:.0f} mm; lowest gripper point {1000 * low:.0f} mm above the board, TCP {1000 * tcp_low:.0f} mm, {dxy:.0f} mm from the pawn")
