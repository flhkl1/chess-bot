"""Workspace geometry, all parametrised (metres, world frame: arm base at the origin, +Y toward the board, +Z up).

Nothing in the planner hard-codes a board or piece size: it reads a `Layout`. The defaults are the
measured team board (24.75 cm, 30.9 mm squares) and Kripner's measured piece profiles; override them once
the Amazon set (issue #5) has been measured. The robot plays Black: row 0 (nearest the arm) is rank 8 and
files a..h run from +X (a) to -X (h), the contract of Kripner's stack and of our src/robot.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np

# Measured piece profiles (Kripner, pieces.json): height, base radius, mass (kg) and the radius of
# 5 mm slices from the base up. Pawn height 33.9 mm; the knight is approximated by its radial profile.
PROFILES = {
    "king":   dict(h=0.0630, mass=0.0128, r=[10.3, 10.0, 8.5, 7.2, 5.3, 4.4, 9.0, 8.6, 6.3, 8.2, 8.2, 6.3, 5.6]),
    "queen":  dict(h=0.0573, mass=0.0070, r=[12.7, 13.0, 9.8, 10.0, 6.7, 5.2, 4.7, 8.0, 6.6, 9.1, 5.4, 1.9]),
    "rook":   dict(h=0.0383, mass=0.0053, r=[12.0, 11.4, 9.6, 7.0, 6.3, 7.8, 9.6, 9.6]),
    "bishop": dict(h=0.0542, mass=0.0039, r=[10.4, 10.2, 8.6, 4.4, 3.7, 7.0, 7.5, 6.7, 6.3, 2.3, 3.0]),
    "knight": dict(h=0.0474, mass=0.0076, r=[12.5, 12.5, 10.7, 11.9, 13.0, 15.4, 14.8, 10.9, 8.0, 8.1]),
    "pawn":   dict(h=0.0339, mass=0.0022, r=[9.4, 9.0, 6.0, 4.3, 5.9, 5.5, 4.8]),
}
def _variant(h_mul, r_mul, mass_mul=1.0, tall=None):
    out = {}
    for t, p in PROFILES.items():
        hm = h_mul * (tall.get(t, 1.0) if tall else 1.0)
        out[t] = dict(h=p["h"] * hm, mass=p["mass"] * mass_mul, r=[x * r_mul for x in p["r"]])
    return out


# parametric piece sets (profiles in the Kripner format, 5 mm slices from the base); "kripner" is the measured one
PIECE_SETS = {
    "kripner": PROFILES,
    "slim": _variant(1.12, 0.88),
    "chunky": _variant(0.92, 1.1, 1.3),
    "tallking": _variant(1.0, 1.0, 1.0, tall={"king": 1.15, "queen": 1.08, "pawn": 0.92}),
}
def _load_mesh_sets():
    import json
    from pathlib import Path
    f = Path(__file__).resolve().parent / "assets" / "mesh_profiles.json"
    if not f.exists():
        return {}
    names = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}
    out = {}
    for pre, ent in json.load(open(f)).items():
        out[pre] = {names[t]: dict(h=ent[t]["h"], mass=ent[t]["mass"], r=ent[t]["r"]) for t in names}
    return out


MESH_SETS = _load_mesh_sets()        # real Staunton meshes (profiles for collision, the mesh itself as visual)
PIECE_SETS.update(MESH_SETS)


def register_piece_profiles(path) -> str:
    """Add a camera-measured piece set (real/measure_pieces.py: {"measured": {typ: {h, r, mass}}}) to PIECE_SETS and
    return its name. The name carries a hash of the profiles, because piece meshes are cached by set name."""
    import hashlib
    import json
    from pathlib import Path
    prof = json.loads(Path(path).read_text())["measured"]
    missing = [t for t in PROFILES if t not in prof]
    if missing:
        raise ValueError(f"{path}: no measured profile for {missing}")
    ps = {t: dict(h=float(prof[t]["h"]), mass=float(prof[t].get("mass", PROFILES[t]["mass"])), r=[float(x) for x in prof[t]["r"]])
          for t in PROFILES}
    name = "measured_" + hashlib.sha1(json.dumps(ps, sort_keys=True).encode()).hexdigest()[:8]
    PIECE_SETS[name] = ps
    return name
PIECE_NAMES = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}


def _rot2(deg):
    c, s = np.cos(np.deg2rad(deg)), np.sin(np.deg2rad(deg))
    return np.array([[c, -s], [s, c]])


@dataclass(frozen=True)
class Layout:
    """Everything in WORLD metres. Robot k stands at robots[k] = (x, y, yaw_deg), faces +Y rotated by yaw, with the pan
    axis 38.8 mm ahead of its origin (extended/stock SO-101). `robot_white[k]` says which colour robot k plays; the
    board is labelled so that robot 0 sits on the side of its own pieces when yaw_deg == 0 (rank 8 near robot 0)."""
    center: tuple = (0.0, 0.238)       # board centre (x, y)
    yaw_deg: float = 0.0               # board yaw about +Z; 0: rank 8 nearest robot 0, a-file toward +X
    square: float = 0.0309
    hinge_gap: float = 0.0             # folding board: extra gap between ranks 4 and 5 (each half moves out by half of it)
    board_thick: float = 0.0235
    border: float = 0.0235             # slab margin outside the 8x8
    piece_scale: float = 1.0
    piece_set: str = "kripner"
    robots: tuple = ((0.0, 0.0, 0.0),)
    arm_raise: float = 0.0055          # height of the arm's base above the table the board stands on (Kripner: cam-stand plate)
    robot_white: tuple = (False,)
    # graveyard trays: per robot, 2 sides x tray_cols x tray_rows slots (slot 0 = spare queen)
    tray_pitch: float = 0.033
    tray_cols: int = 3
    tray_rows: int = 3
    tray_gap: float = 0.02             # from the board slab edge to the first tray column edge
    tray_sides: tuple = (-1, 1)        # which sides of the board get a tray (robot 0's -X / +X); (-1,) = left only
    human_keeps_captures: bool = False # a person plays against the robot and keeps the robot's pieces they capture:
                                       # those are not in the robot's tray (its slots hold only what it captured)
    wrist_geoms: tuple = ()            # extra collision solids on the gripper body, gripper frame (m): ("box", pos, quat,
                                       # half) / ("capsule", fromto, r); the real wrist camera's housing (real/wrist_housing.py)
    # clock (world): body centre, long axis along `clock_yaw_deg`
    clock_center: tuple = (0.200, 0.080)
    clock_yaw_deg: float = 0.0
    clock_size: tuple = (0.100, 0.040, 0.035)   # long, short, height
    button_dx: float = 0.026           # buttons at +-button_dx along the long axis (white at -)
    button_travel: float = 0.006
    button_protrude: float = 0.010
    button_half: float = 0.011

    @property
    def board_top(self) -> float:
        return self.board_thick

    def with_(self, **kw) -> "Layout":
        return replace(self, **kw)

    # ---- squares ----------------------------------------------------------------------------
    def square_xy(self, name: str) -> np.ndarray:
        f = ord(name[0]) - ord("a")
        r = int(name[1]) - 1
        col, row = 7 - f, 7 - r
        l = np.array([(col - 3.5) * self.square, (row - 3.5) * self.square + np.sign(row - 3.5) * 0.5 * self.hinge_gap])
        return np.asarray(self.center, float) + _rot2(self.yaw_deg) @ l

    def square_xyz(self, name: str) -> np.ndarray:
        return np.append(self.square_xy(name), self.board_top)

    def square_of_xy(self, xy) -> str | None:
        d = _rot2(-self.yaw_deg) @ (np.asarray(xy[:2]) - np.asarray(self.center))
        if self.hinge_gap and abs(d[1]) > 0.5 * self.hinge_gap:      # undo the hinge shift (a point inside the gap rounds to a side)
            d = np.array([d[0], d[1] - np.sign(d[1]) * 0.5 * self.hinge_gap])
        col, row = int(np.floor(d[0] / self.square + 4)), int(np.floor(d[1] / self.square + 4))
        if not (0 <= col < 8 and 0 <= row < 8):
            return None
        return "abcdefgh"[7 - col] + str(8 - row)

    # ---- robots ------------------------------------------------------------------------------
    def robot_base(self, k: int) -> np.ndarray:
        return np.array(self.robots[k][:2], float)

    def robot_pan_axis(self, k: int) -> np.ndarray:
        x, y, yaw = self.robots[k]
        return np.array([x, y]) + _rot2(yaw) @ np.array([0.0, 0.0388])

    def robot_of_color(self, white: bool) -> int:
        return self.robot_white.index(white) if white in self.robot_white else 0

    def spare_slot(self, white: bool):
        """(robot, slot index) holding the spare queen of a colour: slot 0 for the robot's own colour, slot 1 for the
        opponent's colour when a single robot serves both."""
        rk = self.robot_of_color(white)
        return rk, (0 if self.robot_white[rk] == white else 1)

    @property
    def first_free_slot(self) -> int:
        return 1 if len(self.robots) > 1 else 2

    # ---- graveyard ---------------------------------------------------------------------------
    @property
    def tray_x_in(self) -> float:
        return 4 * self.square + self.border + self.tray_gap

    def _tray_local(self):
        """Slot positions in robot-0 local axes (x right of the robot, y ahead of the robot origin), nearest first."""
        p = self.tray_pitch
        y0 = self.center[1] - 4 * self.square + 0.5 * p       # first row just inside the board's near edge (robot 0)
        out = []
        for side in self.tray_sides:
            for c in range(self.tray_cols):
                for r in range(self.tray_rows):
                    out.append((side * (self.tray_x_in + (c + 0.5) * p), y0 + r * p))
        out.sort(key=lambda a: np.hypot(a[0], a[1] - 0.0388))
        return out

    def tray_slots(self, k: int) -> list:
        """World xyz of robot k's graveyard slots, nearest-to-the-robot first (index 0 = spare queen)."""
        x, y, yaw = self.robots[k]
        R = _rot2(yaw)
        # local coordinates are relative to robot 0's frame at (robots[0]); robots mirror by their own yaw
        b0 = np.array(self.robots[0][:2])
        res = []
        for lx, ly in self._tray_local():
            res.append(np.append(np.array([x, y]) + R @ np.array([lx - b0[0], ly - b0[1]]), self.board_top))
        return res

    def tray_slot(self, k: int, idx: int) -> np.ndarray:
        s = self.tray_slots(k)
        if idx >= len(s):
            raise IndexError("graveyard full")
        return s[idx]

    def tray_rects(self):
        """[(cx, cy, hx, hy)] world rectangles (axis-aligned) of every tray block (robot x side)."""
        out = []
        p = self.tray_pitch
        for k in range(len(self.robots)):
            x, y, yaw = self.robots[k]
            R = _rot2(yaw)
            b0 = np.array(self.robots[0][:2])
            y0 = self.center[1] - 4 * self.square + 0.5 * p
            for side in self.tray_sides:
                lx = side * (self.tray_x_in + self.tray_cols * p / 2)
                ly = y0 + (self.tray_rows - 1) * p / 2
                c = np.array([x, y]) + R @ np.array([lx - b0[0], ly - b0[1]])
                h = np.array([self.tray_cols * p / 2 + 0.005, self.tray_rows * p / 2 + 0.005])
                out.append((c[0], c[1], h[0], h[1]))
        return out

    # ---- clock -------------------------------------------------------------------------------
    def button_xy(self, color_white: bool) -> np.ndarray:
        """Button pressed by the player who just moved (White's button when White moved)."""
        dx = -self.button_dx if color_white else self.button_dx
        return np.asarray(self.clock_center, float) + _rot2(self.clock_yaw_deg) @ np.array([dx, 0.0])

    @property
    def button_top(self) -> float:
        return self.clock_size[2] + self.button_protrude

    # ---- board_model.json (issue #35 schema, frame robot_base, mm) ------------------------------
    def to_board_model(self, k: int = 0) -> dict:
        """The board model a calibration would produce, generated from the scene (SIM ONLY). Frame: robot k's base, with
        a1 labelled for the colour robot k plays (our labelling: a1 at the board corner given by yaw_deg)."""
        s = self.square
        fd = _rot2(self.yaw_deg) @ np.array([-1.0, 0.0])
        rd = _rot2(self.yaw_deg) @ np.array([0.0, -1.0])
        c = np.asarray(self.center, float)
        a1 = c - 4 * s * fd - 4 * s * rd      # corner of a1
        corners = {"a1": a1, "h1": a1 + 8 * s * fd, "h8": a1 + 8 * s * fd + 8 * s * rd, "a8": a1 + 8 * s * rd}
        x, y, yaw = self.robots[k]
        Rb = _rot2(-yaw)

        def tb(p):
            q = Rb @ (np.asarray(p) - np.array([x, y]))
            return [q[0] * 1000, q[1] * 1000, self.board_top * 1000]

        return dict(version=1, frame="robot_base", corners_mm={n: tb(p) for n, p in corners.items()},
                    corner_sigma_mm={n: [0.0, 0.0, 0.0] for n in corners}, square_mm=s * 1000, square_sigma_mm=0.0,
                    top_surface_z_mm=self.board_top * 1000, z_sigma_mm=0.0, normal=[0, 0, 1],
                    yaw_deg=float(np.degrees(np.arctan2(*(Rb @ fd)[::-1]))), yaw_sigma_deg=0.0,
                    center_mm=tb(c), files_dir=list(Rb @ fd) + [0.0], ranks_dir=list(Rb @ rd) + [0.0],
                    border_mm=self.border * 1000, thickness_mm=self.board_thick * 1000, views_used=["sim"],
                    reproj_rms_px={}, method="sim_ground_truth", notes={})

    @staticmethod
    def from_board_model(bm, k_robot_xy=(0.0, 0.0), robot_yaw_deg: float = 0.0, **kw) -> "Layout":
        """Layout whose board comes from a BoardModel / dict (robot_base frame, mm, a1 labelled by the caller). The robot
        stands at `k_robot_xy` with yaw `robot_yaw_deg` in the world; the model is in that robot's base frame."""
        d = bm if isinstance(bm, dict) else bm.to_dict()
        R = _rot2(robot_yaw_deg)
        b = np.asarray(k_robot_xy, float)
        fd = R @ np.array(d["files_dir"][:2])
        rd = R @ np.array(d["ranks_dir"][:2])
        if fd[0] * rd[1] - fd[1] * rd[0] < 0:
            raise ValueError("board model labelling is mirrored (files x ranks must be clockwise seen from above)")
        c = b + R @ (np.array(d["center_mm"][:2]) / 1000)
        yaw = (float(np.degrees(np.arctan2(fd[1], fd[0]))) + 180.0) % 360.0
        s = d["square_mm"] / 1000
        return Layout(center=(float(c[0]), float(c[1])), yaw_deg=yaw, square=s, piece_scale=s / DEFAULT.square,
                      board_thick=(d.get("thickness_mm") or 23.5) / 1000, border=(d.get("border_mm") or 23.5) / 1000,
                      robots=((float(b[0]), float(b[1]), robot_yaw_deg),), **kw)


DEFAULT = Layout()


def layout_for(square: float, arm: str = "stock", near_gap: float | None = None, two_robots: bool = False,
               robot_white: bool = False, border: float = 0.015, **kw) -> Layout:
    """Board of `square` metres with pieces scaled to match. The pan axis is 38.8 mm ahead of the arm origin and the board's
    near playing-area edge `near_gap` beyond it (centre y = 0.0388 + near_gap + 4 s). Trays sit beside the board; the
    clock sits between the two tray blocks on the +X side at the board's mid line, reachable from both sides.
    `robot_white`: colour of robot 0 (board yaw 180 when True so that rank 1 is nearest). two_robots: robot 1 opposite."""
    s = square / DEFAULT.square
    near_gap = 0.080 if near_gap is None else near_gap   # pan housing (~40 mm radius) must clear the slab edge; near ranks need >= ~78 mm
    cy = DEFAULT.center[1] if arm == "stock" else 0.0388 + near_gap + 4 * square
    pitch = square * 1.1
    cols = 3
    xin = 4 * square + border + 0.02
    robots = ((0.0, 0.0, 0.0),)
    rw = (robot_white,)
    if two_robots:
        robots = ((0.0, 0.0, 0.0), (0.0, 2 * cy, 180.0))
        rw = (robot_white, not robot_white)
    cs = (0.100, min(0.040, square), 0.035)
    cc = (xin + cols * pitch / 2, cy)
    lay = DEFAULT.with_(square=square, piece_scale=s, center=(0.0, cy), tray_pitch=pitch, tray_cols=cols, tray_rows=3,
                        border=border, robots=robots, robot_white=rw, clock_center=cc, clock_size=cs,
                        yaw_deg=180.0 if robot_white else 0.0)
    lay = lay.with_(**kw) if kw else lay
    cs = lay.clock_size
    return lay.with_(clock_size=(cs[0], min(cs[1], square), cs[2]))     # the clock must fit between the two tray blocks
