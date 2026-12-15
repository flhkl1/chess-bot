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
MAX_KING_HEIGHT = 0.095     # m: default cap (FIDE C.02 king 78-102 mm); the 116 mm king of the old 1.84x scale made castling infeasible near the robot base
SET_KING_HEIGHT = {}      # set name -> absolute king height (m) at which the set is built; absent: scale with the square (square / DEFAULT.square)


def register_piece_set(name, profiles, king_height_m=None):
    """Registry hook for new piece sets. `profiles` = {king|queen|rook|bishop|knight|pawn: dict(h=height m at scale 1, mass=kg, r=[slice radii])}
    in the Kripner format (5 mm slices from the base); `king_height_m` = the set's real king height (FIDE C.02: 78-102 mm): the piece scale is then
    king_height_m / profiles['king']['h'], independent of the board's square size. Select it with layout_for(..., piece_set=name)."""
    PIECE_SETS[name] = profiles
    if king_height_m:
        SET_KING_HEIGHT[name] = float(king_height_m)


from . import piece_sets as _piece_sets      # realistic dimensioned sets (assets/piece_sets.json)
_piece_sets.register(PIECE_SETS, SET_KING_HEIGHT)   # also pins each set to its real king height (layout_for then never rescales it)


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
def set_piece_scale(piece_set: str) -> float:
    """Native -> real scale factor of a piece set. A property of the SET (its absolute size), never of the board: a set registered with its real king height is built at that
    height; every other set (measured profiles, Kripner's, the mesh sets) is already in absolute metres at scale 1. Issue #146: pieces and boards are independent objects."""
    if piece_set in SET_KING_HEIGHT:
        return SET_KING_HEIGHT[piece_set] / PIECE_SETS[piece_set]["king"]["h"]
    return 1.0


FIT_MARGIN = 0.003          # m: the widest part of a piece in the lowest FIT_ZONE must leave this much room in its square
FIT_ZONE = 0.015            # m above the base: where neighbours stand next to each other and the jaws grip


def piece_footprint(piece_set: str, scale: float | None = None) -> dict:
    """{type: widest diameter (m) of the piece in the lowest FIT_ZONE} from the set's profile, at the set's absolute size (or `scale`)."""
    sc = set_piece_scale(piece_set) if scale is None else scale
    out = {}
    for t, p in PIECE_SETS[piece_set].items():
        dz = p.get("dz", 0.005)
        rs = [r for i, r in enumerate(p["r"]) if (i + 0.5) * dz * sc <= FIT_ZONE + 1e-9] or p["r"][:1]
        out[t] = 2.0 * max(rs) * 1e-3 * sc
    return out


class PieceSetDoesNotFit(ValueError):
    pass


def check_piece_fit(square: float, piece_set: str, scale: float | None = None, margin: float = FIT_MARGIN) -> None:
    """Refuse (never rescale) a piece set whose pieces do not physically fit the board's squares: widest footprint + margin must be <= the square."""
    fp = piece_footprint(piece_set, scale)
    worst = max(fp, key=fp.get)
    if fp[worst] + margin > square + 1e-9:
        raise PieceSetDoesNotFit(f"piece set '{piece_set}' does not fit a {square * 1000:.2f} mm square: its widest piece ({worst}) is {fp[worst] * 1000:.1f} mm wide at the base, "
                                 f"which needs at least {(fp[worst] + margin) * 1000:.1f} mm ({margin * 1000:.0f} mm margin). Use a smaller set or a larger board; sets are never rescaled to a board.")


PIECE_NAMES = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}


def _rot2(deg):
    c, s = np.cos(np.deg2rad(deg)), np.sin(np.deg2rad(deg))
    return np.array([[c, -s], [s, c]])


def _rig():
    from . import wristrig
    return wristrig


@dataclass(frozen=True)
class Layout:
    """Everything in WORLD metres. Robot k stands at robots[k] = (x, y, yaw_deg), faces +Y rotated by yaw, with the pan
    axis 38.8 mm ahead of its origin (long and stock SO-101). `robot_white[k]` says which colour robot k plays; the
    board is labelled so that robot 0 sits on the side of its own pieces when yaw_deg == 0 (rank 8 near robot 0)."""
    center: tuple = (0.0, 0.238)       # board centre (x, y)
    yaw_deg: float = 0.0               # board yaw about +Z; 0: rank 8 nearest robot 0, a-file toward +X
    square: float = 0.0309
    hinge_gap: float = 0.0             # folding board: extra gap between ranks 4 and 5 (each half moves out by half of it)
    board_thick: float = 0.0235
    border: float = 0.0235             # slab margin outside the 8x8 (real boards: ~15-50 mm; 25 mm on 57 mm tournament vinyl)
    border_lip: float = 0.0            # height of the border above the playing surface (0 = flush; wooden boards ~2-4 mm)
    piece_scale: float = 1.0
    piece_set: str = "kripner"
    robots: tuple = ((0.0, 0.0, 0.0),)
    arm_raise: float = 0.0055          # height of the arm's base above the table the board stands on (Kripner: cam-stand plate)
    robot_white: tuple = (False,)
    scene_tilt: tuple = ()             # 9 numbers (row-major 3x3 R): the scene is the REAL frame rotated by R about `tilt_center`, so the (tilted) board is flat here; the ARM is mounted tilted by R (empty = flat board)
    tilt_center: tuple = (0.0, 0.0, 0.0)
    surface: object = None             # BoardSurface (surface.py): measured height residual over the board plane; None = flat (docs/BOARD_SURFACE.md)
    # graveyard trays: per robot, 2 sides x tray_cols x tray_rows slots (slot 0 = spare queen)
    tray_pitch: float = 0.033
    tray_cols: int = 3
    tray_rows: int = 2
    tray_gap: float = 0.02             # from the board slab edge to the first tray column edge
    tray_sides: tuple = (-1, 1)        # which sides of the board get a tray (robot 0's -X / +X); (-1,) = left only
    human_keeps_captures: bool = False # a person plays against the robot and keeps the robot's pieces they capture:
                                       # those are not in the robot's tray (its slots hold only what it captured)
    wrist_geoms: tuple = field(default_factory=lambda: _rig().geoms())   # extra collision solids on the gripper body, gripper frame (m): ("box", pos, quat,
                                       # half) / ("capsule", fromto, r); the real wrist camera's housing (real/wrist_housing.py)
    wrist_contacts: tuple = field(default_factory=lambda: _rig().contacts())   # the real camera (plate + lens barrel) as solids WITH contacts in the physics (truth world); () = none. The envelope above stays planner-only
    wrist_mass: tuple = field(default_factory=lambda: _rig().mass())   # (mass kg, (x, y, z) m in the gripper frame): the real wrist camera + bracket + housing as a point mass (ESTIMATE, real/wrist_housing.py); DEFAULT = Jack's measured camera (wristrig.py, calib/); () = none, an explicit A/B opt-out
    jaw_shift: float = 0.0             # m the real jaws (and so the TCP between the pads) sit further up the gripper axis than the SO-101 model's (2026-12-04, Jack's long arm: touch-off
                                       # probes put the jaw end ~4.5 mm higher); the gripper body frame, and so the wrist camera's mount, stays where it is. 0 = the model as is
    rail_axis: tuple = ()              # simul rail (#220): (ax, ay, lo, hi): robot 0's base sits on a carriage that slides along the world xy direction (ax, ay) between lo and hi metres from its layout position; () = fixed base
    graveyard_slots: tuple = ()        # simul rail, SLIDING graveyard (user 2026-11-25): ((x, y, carriage_x), ...) world metres, slot 0 = the robot's spare queen, 1 = the other colour's; () = the classic trays beside the board
    spare_per_colour: int = 1          # spare queens per colour (the simul rail's shared row pool holds 2 of each: layout_10ft_D.json rev 12, R{row}POOL)
    spare_pool: bool = False           # True: the spare slots are the first 2 x spare_per_colour of graveyard_slots, ordered by COLOUR (white first), not own/other-colour
    graveyard_pads: tuple = ()         # raised pads (cx, cy, hx, hy) the slots stand on (top flush with the board top), one per slot grid
    station_dx: float = 0.0            # simul rail, station mode: the carriage parks this many metres along the rail from the board's centre line (B-wood: -0.170, docs/SIMUL_RAIL.md "B-wood stations"); 0 = abreast of the centre
    rail_roll_k: float = 7500.0        # carriage roll stiffness about the rail axis, N.m/rad (docs/SIMUL_RAIL.md 3h: the need is 7,500; REPLACE with the bench test's K from ik_chess/scripts/wheel_bench.py, #229). 0 = rigid (no roll joint)
    rail_belt_k: float = 24.0e3        # belt + pulley stiffness at the carriage, N/m (doc section 5: 24 N/mm at mid-stroke of a 4.15 m belt, assumption EA = 25 kN)
    rail_v_max: float = 0.07           # m/s, the STS3215 + 60T GT2 loaded speed (doc 3g: 60-70 mm/s)
    rail_a_max: float = 0.4            # m/s2, the servo's acceleration limit (the driver's CarriageConfig.accel_mm_s2)
    rail_force_max: float = 154.0      # N, the servo's peak (2.94 N.m at the 38.2 mm pulley)
    extra_statics: tuple = ()          # extra fixed obstacles (simul rail: neighbour boards' pieces, strut bars): ('box'|'cyl', cx, cy, z0, hx, hy, hz) world metres; cylinders use hx as radius
    carriage_boxes: tuple = ()         # simul rail: collision boxes that RIDE with the carriage (servo cradle, mast, Pi box, camera head, plank): ('box', cx, cy, z0, hx, hy, hz) in the carriage body's frame, meters (origin = the arm base origin, z0 above the platform top); () = none (hardware/simul_rail/layout_10ft_D.json via ik_chess/scripts/simul_layout_10ft.py)
    table_top: float | None = None     # height (m) of the bare table around the board where pieces stand off it (2026-12-03, long arm at home: no tray platforms, the
                                       # pieces to set up and the captures stand on the table ~18 mm below the board top). None: everything off the board stands at board_top (the sim's trays)
    table_level: bool = False          # the table is level in the REAL (arm) frame, not parallel to the board plane the scene is rotated to (2026-12-04, long arm: the board
                                       # tilts 1.4 deg; carried along it the table stood 6.4 mm high at (-287, 389) and a touch-off found it at most 2.75 mm there)

    @property
    def board_top(self) -> float:
        return self.board_thick

    def on_slab(self, xy, margin=0.0) -> bool:
        """True if world xy is over the board slab (the 8 x 8, the hinge gap and the border), `margin` m wider on every side."""
        d = _rot2(-self.yaw_deg) @ (np.asarray(xy, float)[:2] - np.asarray(self.center, float))
        h = 4 * self.square + self.border + self.hinge_gap / 2 + margin
        return bool(abs(d[0]) <= h and abs(d[1]) <= h)

    def table_z_at(self, xy) -> float:
        """Scene height (m) of the bare table at scene xy: `table_top`, or with `table_level` the real-frame level plane z = table_top seen from the
        tilted scene (the real point C + R^T (p - C) has z = table_top)."""
        if not self.table_level or not self.scene_tilt:
            return float(self.table_top)
        R = np.asarray(self.scene_tilt, float).reshape(3, 3)
        C = np.asarray(self.tilt_center, float)
        return float(C[2] + (float(self.table_top) - C[2] - R[0, 2] * (float(xy[0]) - C[0]) - R[1, 2] * (float(xy[1]) - C[1])) / R[2, 2])

    def table_normal(self):
        """Scene direction of the table's up vector: the real vertical with `table_level` (R e_z), else the scene's z."""
        if not self.table_level or not self.scene_tilt:
            return np.array([0.0, 0.0, 1.0])
        return np.asarray(self.scene_tilt, float).reshape(3, 3)[:, 2].copy()

    def top_at(self, xy) -> float:
        """Surface height (m) under world xy: `board_top` for a flat board, else the BoardSurface; off the slab, the table (`table_z_at`) when the layout has
        one. Planner/world code uses this, never `board_top`, for anything tied to a place."""
        if self.table_top is not None and not self.on_slab(xy):
            return self.table_z_at(xy)
        return self.board_top if self.surface is None else float(self.surface.height(np.asarray(xy, float)[:2]))

    @property
    def top_max(self) -> float:
        """Highest playing-surface point (m): the reference for transport clearance and hover heights (== board_top on a flat board)."""
        return self.board_top if self.surface is None else self.surface.top_max()

    def normal_at(self, xy):
        return np.array([0.0, 0.0, 1.0]) if self.surface is None else np.asarray(self.surface.normal(np.asarray(xy, float)[:2]))

    def square_top(self, name: str) -> float:
        return self.top_at(self.square_xy(name))

    def piece_height(self, typ: str) -> float:
        """Height (m) of a piece type of THIS layout's set at its absolute size."""
        return PIECE_SETS[self.piece_set][typ]["h"] * self.piece_scale

    @property
    def tallest(self) -> float:
        """Height (m) of the tallest piece of the layout's set: what the transport, hover, camera-framing and scan heights are built from (never `piece_scale x constant`)."""
        return max(self.piece_height(t) for t in PIECE_SETS[self.piece_set])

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
        xy = self.square_xy(name)
        return np.append(xy, self.top_at(xy))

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

    def spare_slot(self, white: bool, n: int = 0):
        """(robot, slot index) holding spare queen number `n` (0 = the first) of a colour. Classic layouts (spare_pool False, one spare per colour): slot 0 for the robot's own colour,
        slot 1 for the opponent's colour when a single robot serves both. Shared pool (spare_pool True, simul rail rev 12): slots 0..spare_per_colour-1 are the WHITE queens, the next
        spare_per_colour the BLACK queens."""
        if not 0 <= n < self.spare_per_colour:
            raise IndexError(f"spare queen {n} of {self.spare_per_colour}")
        rk = self.robot_of_color(white)
        if self.spare_pool:
            return rk, (0 if white else self.spare_per_colour) + n
        return rk, (0 if self.robot_white[rk] == white else self.spare_per_colour) + n

    @property
    def first_free_slot(self) -> int:
        return 1 if len(self.robots) > 1 else 2 * self.spare_per_colour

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
                    out.append((self.center[0] + side * (self.tray_x_in + (c + 0.5) * p), y0 + r * p))      # x from the BOARD centre (it was from world x = 0: wrong for any board not at x = 0, cb-5in4)
        r0 = self.robots[0]
        out.sort(key=lambda a: np.hypot(a[0] - r0[0], a[1] - (r0[1] + 0.0388)))      # nearest the robot (it was hard-wired to a robot at the world origin)
        return out

    def tray_slots(self, k: int) -> list:
        """World xyz of robot k's graveyard slots, nearest-to-the-robot first (index 0 = spare queen)."""
        if self.graveyard_slots:
            return [np.array([g[0], g[1], self.board_top]) for g in self.graveyard_slots]
        x, y, yaw = self.robots[k]
        R = _rot2(yaw)
        # local coordinates are relative to robot 0's frame at (robots[0]); robots mirror by their own yaw
        b0 = np.array(self.robots[0][:2])
        res = []
        for lx, ly in self._tray_local():
            sxy = np.array([x, y]) + R @ np.array([lx - b0[0], ly - b0[1]])
            z = self.board_top if self.table_top is None else self.table_z_at(sxy)       # no platform: the slots are on the table
            res.append(np.append(sxy, z))
        return res

    def slot_carriage_x(self, idx: int) -> float:
        """World x (m) the carriage must be at to reach graveyard slot `idx` (sliding graveyard only)."""
        return float(self.graveyard_slots[idx][2])

    def tray_slot(self, k: int, idx: int) -> np.ndarray:
        s = self.tray_slots(k)
        if idx >= len(s):
            raise IndexError("graveyard full")
        return s[idx]

    def tray_rects(self):
        """[(cx, cy, hx, hy)] world rectangles (axis-aligned) of every tray block (robot x side)."""
        if self.graveyard_slots:
            return [tuple(r) for r in self.graveyard_pads]
        out = []
        p = self.tray_pitch
        for k in range(len(self.robots)):
            x, y, yaw = self.robots[k]
            R = _rot2(yaw)
            b0 = np.array(self.robots[0][:2])
            y0 = self.center[1] - 4 * self.square + 0.5 * p
            for side in self.tray_sides:
                lx = self.center[0] + side * (self.tray_x_in + self.tray_cols * p / 2)
                ly = y0 + (self.tray_rows - 1) * p / 2
                c = np.array([x, y]) + R @ np.array([lx - b0[0], ly - b0[1]])
                h = np.array([self.tray_cols * p / 2 + 0.005, self.tray_rows * p / 2 + 0.005])
                out.append((c[0], c[1], h[0], h[1]))
        return out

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
        lay = Layout(center=(float(c[0]), float(c[1])), yaw_deg=yaw, square=s,
                     board_thick=(d.get("thickness_mm") or 23.5) / 1000, border=(d.get("border_mm") or 23.5) / 1000,
                     robots=((float(b[0]), float(b[1]), robot_yaw_deg),), **kw)
        if "piece_scale" not in kw:
            lay = lay.with_(piece_scale=set_piece_scale(lay.piece_set))        # the set's own absolute size: the board never sets the piece size (#146)
        check_piece_fit(lay.square, lay.piece_set, lay.piece_scale)
        return lay


DEFAULT = Layout()


ARM_NEAR_GAP = {"stock": 0.065, "long_fallback30": 0.070}      # board near edge to pan axis (m): short arm tuned by the reach gate, long arm by the near-rank grasps
LONG_ARM_MIN_NEAR_GAP = 0.080       # m: the long arm (ext: dU + dF >= 250 mm) never gets a near gap below 80 mm (user decision 2026-12-04, #406/#400: at 75 mm the planned path passes 7.5 mm from the board slab and the executed first pick of every far square trips the tracking guard; 80-100 mm pass). The stock arm is unchanged.


def default_square(arm) -> float:
    """Largest all-green (every square <= 15 deg tilt) board for the arm, from the reach gate: short 30 mm, long 57 mm."""
    from .scene import arm_name
    a = arm_name(arm)
    if a.startswith("ext:"):                      # parametric arm: the 57 mm class needs dU + dF >= ~250 mm
        dU, dF = (float(x) for x in a[4:].split(","))
        return 0.057 if dU + dF >= 250 else (0.040 if dU + dF >= 100 else 0.030)
    return {"stock": 0.030, "long": 0.057, "long_fallback30": 0.057}.get(a, 0.040)


def layout_for(square: float, arm="short", near_gap: float | None = None, two_robots: bool = False,
               robot_white: bool = False, border: float = 0.015, **kw) -> Layout:
    """Board of `square` metres with the pieces of `piece_set` at THEIR OWN absolute size (never scaled to the board: #146; a set that does not fit the square is refused). The pan axis is 38.8 mm ahead of the arm origin and the board's
    near playing-area edge `near_gap` beyond it (centre y = 0.0388 + near_gap + 4 s). Trays sit beside the board; the
    `robot_white`: colour of robot 0 (board yaw 180 when True so that rank 1 is nearest). two_robots: robot 1 opposite."""
    from .scene import arm_name
    an = arm_name(arm)
    long_arm = an.startswith('ext:') and sum(float(x) for x in an[4:].split(',')) >= 250
    near_gap = ARM_NEAR_GAP.get(an, (0.100 if border <= 0.040 else 0.113) if long_arm else 0.080) if near_gap is None else near_gap   # long arms: 100 mm (113 mm for borders 41-51 mm): arm agent #53, keeps the shoulder spring taut on rank 1   # pan housing (~40 mm radius) must clear the slab edge; near ranks need >= ~78 mm
    if long_arm and near_gap < LONG_ARM_MIN_NEAR_GAP - 1e-9:
        import warnings
        warnings.warn(f"long arm: near gap {near_gap * 1000:.0f} mm raised to the {LONG_ARM_MIN_NEAR_GAP * 1000:.0f} mm minimum (#406: at 75 mm the first far pick trips the tracking guard)", stacklevel=2)
        near_gap = LONG_ARM_MIN_NEAR_GAP
    near_gap = max(near_gap, border + 0.050)           # pan axis >= border + 50 mm from the PLAYING area (housing ~40 mm radius + margin, arm agent's rule)
    cy = 0.0388 + near_gap + 4 * square
    pitch = square * 1.1
    cols = 3
    robots = ((0.0, 0.0, 0.0),)
    rw = (robot_white,)
    if two_robots:
        robots = ((0.0, 0.0, 0.0), (0.0, 2 * cy, 180.0))
        rw = (robot_white, not robot_white)
    lay = DEFAULT.with_(square=square, center=(0.0, cy), tray_pitch=pitch, tray_cols=cols, tray_rows=2,
                        border=border, robots=robots, robot_white=rw,
                        yaw_deg=180.0 if robot_white else 0.0)
    lay = lay.with_(**kw) if kw else lay
    if "piece_scale" not in kw:                # the set's own absolute size (an explicit piece_scale keyword is an expert override: the superseded "@57" sets)
        lay = lay.with_(piece_scale=set_piece_scale(lay.piece_set))
    check_piece_fit(lay.square, lay.piece_set, lay.piece_scale)
    return lay
