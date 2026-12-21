"""The wrist-camera closed loop for the last centimetres of a pick and a place, the same code in simulation and on the robot.

Everything is in the BOARD frame B (x along files a->h, y along ranks 1->8, z up, origin at the board centre, metres). The loop never
trusts forward kinematics for position: every frame it measures the wrist camera against the board lattice (corner model + PnP),
turns that into the TCP through the camera-to-TCP calibration, and compares it with the piece, which was measured in the same frame
(PiecePose keypoints, fused over frames). Arm errors (joint offsets, sag, backlash, the board model) cancel; the camera-to-TCP
calibration does not (the post-release look can learn it, `self_cal`).

The world is anything with:
  move_tcp(xy, z)        command the TCP to (xy, z) in B with the planner's jaw orientation; return when the arm is still
  cam_prior()            the camera pose in B that forward kinematics predicts for the last command (a prior only)
  frame(tag)             a BGR wrist frame, full size, undistorted, matching the intrinsics K
  T_cam_tcp              4x4, the TCP in the camera frame (hand-eye + TCP definition)
  R_tcp_nominal()        the TCP orientation in B from forward kinematics (used only before the first measurement of a place)
  on_look(rec, img, bp, T_tcp, ctrl)   optional hook after each look (the simulator adds the truth; the robot saves the frame)
and, for the jaw (used when present):
  set_grasp_offset(off)  from now on "the TCP" of move_tcp / T_cam_tcp is the GRASP POINT: off metres from the real TCP toward the moving
                         jaw. The TCP (gripper_frame_link) lies on the fixed pad's inner face; the grasp point is where the piece's axis
                         must be for the fixed pad to stand `margin` off it (off = piece radius + margin), as the runner's planner aims.
  headings(xy, z)        [(roll, unit vector of the jaw axis in B)] the arm can take at (xy, z); set_roll(roll) picks one
  jaw_shape              grasp_world.JawShape (the jaws' outline per height), for the heading and opening choice
  jaw_open(gap)          open to `gap` (m, between the pads); jaw_close(gap) close toward `gap` (clamped to the closed stop) ->
                         dict(gap, stalled: the jaw stopped clearly short of the command, i.e. on something); jaw_reading() -> gap
sim_pick.Episode is the simulated world; real_world.RealWorld wraps the long-arm runner's Session.

Modes: open (no camera), hover (one look and one correction at hover, then blind), loop (look-correct at every level down to the
grasp / release height). The in-hand offset of the push grasp: the piece ends on the fixed pad (u = -margin from the grasp point) and
keeps its v, which the loop takes from its last measurement before closing.
The jaw (loop): before the descent the heading (wrist roll) and the opening are chosen so that both jaws clear the neighbours (the
widest opening with clearance, Jack's 9 / 26 mm first: a closed loop needs less); after the close the grip is checked (the jaw stalled
on something, it did not close further while lifting, and from the carry height the piece is no longer standing on its square);
a failed grip is opened, re-measured from the hover and tried again.
"""
from dataclasses import dataclass, field
import os

import numpy as np

from perceive import INNER, inv, project
from piece_fit import fuse as fuse_reads

def cv2_rodrigues(x):
    """Rotation vector <-> matrix (3-vector in: matrix out; matrix in: 3-vector out)."""
    import cv2
    x = np.asarray(x, float)
    return cv2.Rodrigues(x.reshape(3, 1))[0] if x.size == 3 else cv2.Rodrigues(x)[0].ravel()


STANDOFF = 0.009                             # push grasp: the fixed pad stands 9 mm off the piece (table_push_grasp)
G_FROM_TCP = np.diag([-1.0, 1.0, -1.0])      # gripper_link axes from the TCP frame: x toward the moving jaw (u), y along the pads (v)


LOOK_FAST_MM = 3.0          # speedplan: see steady_look
# fewer stops (2026-12-17, onfly/DESIGN.md). CL_FEW_STOPS=0 puts every old look back. Offline on the 17 game1216 runs:
#  * 71 looks that found no board were looked at AGAIN from the same pose (the arm never moved between them): 0 of 71 found one, 3.3 s each;
#  * nadir0 and nadir1 read the piece 0.43 mm apart (median, p90 0.97, n=45), nadir0 and the hover 1.0 mm (p75 1.8): the second read adds nothing when the first agrees;
#  * post0 and post1 (the two looks after a release) read the piece 0.7 mm apart.
FEW_STOPS = os.environ.get("CL_FEW_STOPS", "1") != "0"
NADIR_AGREE_MM = float(os.environ.get("CL_NADIR_AGREE_MM", "1.5"))     # the 2nd read from above is skipped when the 1st is this near the hover's
POST_AGREE_MM = float(os.environ.get("CL_POST_AGREE_MM", "3.0"))       # the 2nd look after a release is skipped when the 1st read the piece this near the center
# 2026-12-20 (game1219c: the knight set down on c3 read 25 mm off from the side, its base keypoint at the image's top edge, and the
# adjustment moved a well-placed piece 25 mm away): a post-release read this far off the aim or more is read again from straight above
# (the camera over the piece, as nadir_look) before anyone acts on it; further than POST_CONFIRM_AGREE_MM from it, the read from above
# replaces it. CL_POST_CONFIRM_MM=0: off; -1: every post-release read (a test of the motion in the twin, whose reads are exact).
POST_CONFIRM_MM = float(os.environ.get("CL_POST_CONFIRM_MM", "8.0"))
POST_CONFIRM_AGREE_MM = float(os.environ.get("CL_POST_CONFIRM_AGREE_MM", "8.0"))


def confirm_choice(side_xy, above_xy, agree_m):
    """The post-release read checked against the read from straight above (board xy, m; above None = nothing read there).
    -> (xy to use, verdict): within agree_m the two are averaged ("agrees"); further apart the view from above wins ("replaced");
    no read from above keeps the side read ("unconfirmed")."""
    side = np.asarray(side_xy, float)
    if above_xy is None:
        return side, "unconfirmed"
    above = np.asarray(above_xy, float)
    if float(np.linalg.norm(above - side)) <= agree_m:
        return (side + above) / 2, "agrees"
    return above, "replaced"


@dataclass
class LoopConfig:
    gain: float = 0.8                 # share of the measured error corrected per step
    look_frames: int = 1              # frames with a board pose taken per look; the median one is used (see steady_look). 1: off
    look_retries: int = 0             # ... and this many more frames when some gave no pose
    need_piece: bool = False          # stop before the descent when the hover's looks read no piece on the square
    decisive: bool = False            # the real arm (user, 2026-12-05: 'too conservative, it tunes for ages and the pose drifts'): read
                                      # the piece from the hover only, turn the gripper once to an orientation it can keep all the way
                                      # down with LEVEL jaws (world.reorient), one level above the piece, fewer looks, looser tolerances
    z_tol: float = 0.002              # a level counts as converged within this height error (m)
    tol_along_mm: float = 0.0         # > 0: the xy tolerance is ACROSS the jaw axis (the narrow pads) and this one along it (the opening)
    step_tol_along_mm: float = 0.0    # > 0: the step-in's own tolerance ALONG the jaw axis (mm), instead of tol_along_mm. The rig's 6 mm along-tolerance
                                      # lets the pad end up anywhere within 6 mm of where the step-in aimed it (2026-12-17); the step-in needs ~1 mm
    step_clear_mm: float = 0.0        # > 0: skip the step-in when the jaw plan's clearance to a neighbor is under the step's length plus this (mm)
    seed_gain: float = 0.0            # > 0: the first look's prediction is FK moved by droop_prior(gain); other gains are tried when it finds no pose
    seed_retry: bool = False          # the same retries with seed_gain 0: the first look starts from FK as it is (a rig whose calibration holds the
                                      # sag) and tries the droop gains, nearest first, only when FK alone finds no pose
    tcp_bias: tuple = (0.0, 0.0, 0.0) # m, board frame: where the grasp point really is minus where vision puts it (seen at the rig)
    grasp_bias: tuple = (0.0, 0.0, 0.0)   # m, GRIPPER frame (u toward the moving jaw, v along the pads, w): the same kind of correction, but it
                                      # turns with the gripper. A camera-to-pads error is fixed in this frame; tcp_bias is right for one heading only
    deadband_mm: float = 0.5          # per axis: smaller errors are not corrected
    tol_mm: float = 0.8               # a level counts as converged under this xy error
    final_tol_mm: float = 0.5         # the same at the grasp / release height
    levels: tuple = (0.065, 0.045)    # intermediate TCP heights of the descent (m), used when above the pre-grasp height
    hover_min: float = 0.092          # hover TCP height (m): at least this, and at least the piece height + hover_clear
    hover_clear: float = 0.035
    pre_above: float = 0.012          # pre-grasp height above the grasp height (jaw tips over the crown)
    place_pre_above: float = 0.008
    place_above: float = 0.001        # release with the base this high over the board
    carry_min: float = 0.092
    carry_above: float = 0.07
    piece_min_z: float = 0.045        # lowest level whose frame is also read for the piece
    pp_rot180: bool = True            # PiecePose on the frame turned 180 deg (heads up, as in its training views)
    pp_imgsz: int = 1280              # PiecePose input size. On the rig's close looks the piece is too large at 1280: 800 there (set42/README.md)
    fuse: str = "fit_free"            # fit_free (piece_fit.fuse, height free; chosen on val) | fit_h (top only, height known) | median | mean
    final_servo: bool = True          # correct again at the grasp / release height
    post_look: bool = True            # after a release, read where the piece stands
    self_cal: bool = False            # learn the camera-to-seat error from the post-release reads
    log_all_reads: bool = False       # benchmark: PiecePose at every pick frame, logging only
    margin: float = 0.009             # the runner's table push grasp: fixed pad stand-off (table_grip_margin_m)
    open_extra: float = 0.026         # ... and jaw opening beyond the piece diameter (table_open_extra_m)
    adapt_jaw: bool = True            # loop: choose the heading and the opening by the neighbours' clearance
    jaw_options: tuple = ((0.009, 0.026), (0.007, 0.020), (0.006, 0.016), (0.005, 0.013))   # (margin, open_extra), widest first
    clear_min: float = 0.002          # a jaw plan needs this clearance to every neighbour (m)
    clear_want: float = 0.002         # ... and a narrower opening is taken to get this much (see plan_jaw). = clear_min: off.
                                      # 0.008 was tried on the one case it was written for and did not clear it (the pawn stands
                                      # in the closing jaw's lane at every opening): untested beyond that, so off
    gentle_clear: float = 0.012       # loop: with a neighbour closer to the jaw than this, the last levels are done gently (see tight)
    gentle_tries: int = 3             # ... with this many more looks at the grasp / release height
    close_gap: float = 0.0            # close toward this gap (the jaw's closed stop): a piece stalls the servo short of it
    grip_check: bool = True           # loop: check the grip and retry
    retries: int = 1
    lift_check: float = 0.020         # lift this much above the grasp height and re-read the jaw
    release_extra: float = 0.010      # release: open to the piece diameter + this
    release_options: tuple = (0.010,)  # loop: ... or less, the widest of these that clears the destination's neighbours. (0.010,
                                      # 0.006, 0.003) is --release_adapt 1: written for a pawn put between five pieces, where it
                                      # changed nothing (the jaw's own footprint was what did not fit): untested, so off)
    step_narrow: bool = True          # loop: narrow the jaw by the step-in's length before it (see step_in)
    read_gate: float = 0.005          # loop: a piece read this far (m) from the estimate of two or more earlier reads is left out
    edge_look: bool = True            # no board pose at the hover / carry height (edge squares: the camera, 42 mm to one side of the
    edge_in: float = 0.040            # TCP, looks off the board): look from this far toward the board centre and bring that
    edge_tries: int = 2               # command correction back over the target
    nadir_look: bool = True           # loop: read the piece once more from (nearly) straight above it (see nadir_look)
    nadir_keep: float = 0.015         # ... with the camera this far short of the piece (the nadir is at the image's top edge)
    nadir_reads: int = 2
    nadir_skip: str = ""              # piece letters read from the hover only (no nadir look): "N" (see nadir_look)
    nadir_lock: bool = True           # ... and after such a read, do not read the piece again from the low, oblique levels
    step_in: bool = True              # loop: with the jaws around the piece, bring the fixed pad close before closing (see step_in)
    view_bias: float = 0.0            # the piece reader's bias toward the camera along the viewing direction (m): added back to
                                      # every read (sim renders: 1.0 mm, see HANDOFF; measure it for another camera / model)
    step_stuck_frac: float = 0.0      # > 0 (step-in): a correction of step_stuck_min..max mm after which the measured TCP moved less than this fraction of it
                                      # did not move the arm (the servos ignore under ~0.8 deg): stop, take the command back (step_stuck)
    step_stuck_min_mm: float = 0.8
    step_stuck_max_mm: float = 2.0    # bigger corrections that did nothing add up with the next one and get past the deadband
    step_push: bool = False           # step-in: when the encoders show the step's own move did not happen, push it once past the deadband
    step_push_gain: float = 0.75      # the push adds this share of the missing step: a servo that crosses its deadband can run on to the
                                      # new goal, and a full push (goal two steps away) could then put the fixed pad past the piece
    step_tries: int = 5               # looks (and corrections) of the step-in: small corrections next to the piece are made without
                                      # the anti-backlash overshoot, so one against a joint's last motion is partly lost in the gear
                                      # gap and takes several rounds
    place_upright: int = 2            # loop: the held piece is upright, not along the gripper's axis (see place): 0 off, 1 across
                                      # the jaw only, 2 both ways, 3 both ways but along the pads not for queens and kings
    release_back: float = 0.004       # loop: after the release step the fixed pad this far off the piece before the lift (m)
    reclose: bool = True              # loop: close twice (see reclose_shift)
    reclose_min: float = 0.0006       # ... when the first close pushed the piece between this
    reclose_max: float = 0.005        # ... and this (m)
    reclose_margin: float = 0.0003    # ... with the pad this far from where the piece stood
    reclose_open: float = 0.006       # ... after opening the jaw by this
    seat_from_gap: bool = True        # loop: the piece's place across the jaw for the put-down = half the jaw's reading (see place)
    seat_max_dev: float = 0.004       # ... unless that is further than this from the model (a reading that cannot be the piece)
    seat_span: float = 0.0            # ... or (if > 0) within this of the range from the piece's radius at the grasp height to its
                                      # widest under the pads (sim_pick: 1.5 mm)
    view_roll: bool = True            # loop: prefer a jaw heading whose camera sees enough of the board (see view_count)
    view_hover: int = 16              # ... this many inner corners from the hover / carry height
    view_low: int = 10                # ... and this many from the pre-grasp / pre-release height
    jaw_cal: bool = True              # loop: correct the camera-to-TCP calibration from the jaw's outline in the frames (jaw_cal.py)
    jaw_cal_frames: int = 4           # ... from this many frames at different arm poses on
    jaw_cal_min_h: float = 0.055      # ... taken with the camera at least this high over the board (m; the camera rides 34 mm over the TCP)
    jaw_cal_single: float = 0.002     # ... or at once when the correction is at least this (m) and it is the pick's first fit
    jaw_cal_any: bool = True          # ... a later fit is used when it agrees with ANY earlier fit of the pick (not the last only)
    jaw_cal_starts: int = 1           # ... jaw_cal.fit(starts=)
    moved_in_jaw: float = 0.002       # a low grip (pick(alt=)) that lets the jaw close this much further at the lift is put back
                                      # and taken again at the other height
    jaw_cal_jk: float = 0.0015        # ... the pick's first fit is used at once only if leaving any one frame out moves it less than
                                      # this (m; 0: no such check)
    jaw_cal_agree_rel: float = 0.25
    jaw_cal_agree: float = 0.0008     # ... once two fits in a row put the TCP within this (m)
    jaw_cal_sigma: float = 0.001      # ... shrunk toward the calibration by d^2 / (d^2 + sigma^2): a fit is good to about this (m)
    close_margin: float = 0.001       # ... to this far from the piece (m)
    fuse_views: bool = False          # loop: the piece = the mean of the hover reads' fit and the reads from above (see nadir_look)
    view_gate: float = 0.003          # ... unless the two are further apart than this (m): then the hover's alone
    nb_read: bool = False             # loop: read the NEIGHBOURS too (every detection of the frames the piece is read in, and of
                                      # the place's frames), plan the jaw and the place with where they stand (see note_neighbours)
    nb_prior: float = 0.002           # ... the told position of a neighbour is good to this (sd per axis, m)
    nb_sigma: float = 0.001           # ... the median of two or more reads to this (one read: 1.5 times)
    nb_match: float = 0.4             # ... a detection is the neighbour it is nearest to, within this many squares
    base_gap: float = 0.0015          # ... place: keep the held piece's base this far (m) from every neighbour's
    place_shift_max: float = 0.003    # ... by aiming up to this far (m) off the square's centre

    @staticmethod
    def from_args(a):
        return LoopConfig(gain=a.gain, deadband_mm=a.deadband, pp_rot180=bool(a.pp_rot180), pp_imgsz=int(getattr(a, "pp_imgsz", 1280)), fuse=a.fuse,
                          piece_min_z=a.piece_min_z,
                          final_servo=bool(a.final_servo), post_look=bool(a.post_look), self_cal=bool(a.self_cal),
                          log_all_reads=bool(getattr(a, "log_all_reads", 0)), adapt_jaw=bool(getattr(a, "adapt_jaw", 1)),
                          grip_check=bool(getattr(a, "grip_check", 1)), retries=int(getattr(a, "retries", 1)),
                          edge_look=bool(getattr(a, "edge_look", 1)), step_in=bool(getattr(a, "step_in", 1)),
                          nadir_look=bool(getattr(a, "nadir_look", 1)), nadir_lock=bool(getattr(a, "nadir_lock", 1)),
                          nadir_skip=str(getattr(a, "nadir_skip", "") or ""),
                          nadir_keep=float(getattr(a, "nadir_keep_mm", 15.0)) / 1000, jaw_cal=bool(getattr(a, "jaw_cal", 1)),
                          seat_from_gap=bool(getattr(a, "seat_from_gap", 1)), reclose=bool(getattr(a, "reclose", 1)), place_upright=int(getattr(a, "place_upright", 2)),
                          release_back=float(getattr(a, "release_back_mm", 4.0)) / 1000,
                          step_narrow=bool(getattr(a, "step_narrow", 1)), read_gate=float(getattr(a, "read_gate_mm", 5.0)) / 1000,
                          jaw_cal_jk=float(getattr(a, "jaw_cal_jk_mm", 1.5)) / 1000,
                          jaw_cal_starts=int(getattr(a, "jaw_cal_starts", 1)),
                          seat_span=float(getattr(a, "seat_span_mm", 0.0)) / 1000,
                          jaw_cal_any=bool(getattr(a, "jaw_cal_any", 1)), clear_want=float(getattr(a, "clear_want_mm", 2.0)) / 1000,
                          gentle_clear=float(getattr(a, "gentle_clear_mm", 12.0)) / 1000,
                          fuse_views=bool(getattr(a, "fuse_views", 1)), view_gate=float(getattr(a, "view_gate_mm", 3.0)) / 1000,
                          nb_read=bool(getattr(a, "nb_read", 0)), base_gap=float(getattr(a, "base_gap_mm", 1.5)) / 1000,
                          place_shift_max=float(getattr(a, "place_shift_max_mm", 3.0)) / 1000,
                          release_options=(0.010, 0.006, 0.003) if getattr(a, "release_adapt", 0) else (0.010,),
                          view_bias=float(getattr(a, "view_bias_mm", 0.0)) / 1000, step_tries=int(getattr(a, "step_tries", 5)),
                          view_roll=bool(getattr(a, "view_roll", 1)), nadir_reads=int(os.environ.get("CL_NADIR_READS") or getattr(a, "nadir_reads", 2)),
                          levels=tuple(float(x) / 1000 for x in str(getattr(a, "levels_mm", "65,45")).split(",") if x.strip()),
                          close_margin=float(getattr(a, "close_margin_mm", 1.0)) / 1000)


@dataclass
class RobotState:
    """What persists from move to move on one robot: the learnt camera-to-seat correction (gripper axes, m) and its sample count;
    the camera-to-jaw correction read off the jaw's own outline in the wrist frames (jaw_cal: he_fix multiplies the calibrated
    camera<-TCP transform from the left; jawcal holds the frames; he_cand is the last fit, used once a second one agrees)."""
    b_g: np.ndarray = field(default_factory=lambda: np.zeros(3))
    n: int = 0
    he_fix: np.ndarray = field(default_factory=lambda: np.eye(4))
    he_cand: np.ndarray = None
    jawcal: object = None
    he_fits: list = field(default_factory=list)      # the TCP (camera frame) of every fit of this pick
    cal_ok: bool = False                             # this pick's first accepted fit stood the jackknife


# What the joint encoders do not see (gears, horn, the printed links bending), measured 2026-12-06 with the shoulder spring OFF at
# the hover over e5 (camera 0.475 m from the base axis): the camera sits 28 mm lower, 11 mm sideways and 3 mm nearer the base than
# FK from the measured joints says, pitched 5.25 deg. Between e5 and e4 the drop grew as the reach squared. With the spring on the
# same numbers are about 0.35 of these.
SEED_DEFAULT = (0.475, (0.0110, -0.0031, -0.0281), (5.25, -1.2, 1.8))


def _rot(rv):
    th = float(np.linalg.norm(rv))
    if th < 1e-12:
        return np.eye(3)
    k = np.asarray(rv, float) / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * (K @ K)


def droop_prior(T_prior, base, r0, off, rot_deg, gain=1.0):
    """The camera pose FK predicts (T_B_cam), moved by the droop the encoders do not see at this reach: off = (sideways, away from
    the base, up) in metres and rot_deg about the same three axes, both measured at reach r0; the drop and the sideways shift grow
    with the reach (squared and linear), the angles linearly. gain scales all of it (0: FK as it is)."""
    T = np.array(T_prior, float)
    d = T[:2, 3] - np.asarray(base, float)[:2]
    r = float(np.linalg.norm(d))
    if r < 1e-6 or gain == 0.0:
        return T
    rad = np.r_[d / r, 0.0]
    tang, up, k = np.array([-rad[1], rad[0], 0.0]), np.array([0.0, 0.0, 1.0]), r / r0
    T[:3, :3] = _rot(gain * np.radians(rot_deg[0] * k * tang + rot_deg[1] * rad + rot_deg[2] * up)) @ T[:3, :3]
    T[:3, 3] += gain * (off[0] * k * tang + off[1] * rad + off[2] * k * k * up)
    return T


POST_READ_SQ = 0.75      # the look after a release reads the piece up to this far from the square's center (squares; 0.5 elsewhere)


class WristServo:
    def __init__(self, world, per, K, cfg: LoopConfig, robot: RobotState = None, log=None):
        self.w, self.per, self.K, self.c = world, per, K, cfg
        self.fuse_rule = "top" if cfg.fuse == "fit_h" else "free"
        self.robot = robot if robot is not None else RobotState()
        self.log = log if log is not None else []
        self.fails = 0
        self.cam_fix, self.trusted = np.eye(4), False
        self.n_fix, self.seed_g, self.dz0 = 0, float(cfg.seed_gain), 0.0   # dz0: the height correction a pick or place starts with
        self.last_T_tcp, self.last_T_cam, self.moved_since_look = None, None, False
        self.piece_locked, self.gripping, self.mode, self.jc_on = False, False, None, False
        self.gap_held = None                 # the jaw's reading with the piece in it (m), after the first lift
        self.u_est, self.T_close = 0.0, None # the piece from the grasp point across the jaw, and the TCP, at the last look before the close
        self.held = False
        self.cmd_xy, self.cmd_dz = None, 0.0
        self.last_read = None
        self.jaw_plan = None
        self.release_extra_now, self.open_now = cfg.release_extra, None
        self.others, self.others0, self.nb_reads, self.nb_want = [], [], [], False
        self.prof, self.place_off = None, np.zeros(2)

    # ------------------------------------------------------------------ measurement
    def predict_cam(self):
        return self.cam_fix @ self.w.cam_prior()

    def reseed(self):
        """After a long move: forget the last measured correction (it belongs to the other reach) and predict from the droop model
        again, at the gain the first look of this run measured."""
        self.cam_fix, self.trusted, self.n_fix = np.eye(4), False, 0

    def seeded_pose(self, img, pred0):
        """The first look of a run (or after reseed): FK is off by what the encoders do not see, more than the lattice labelling and
        the 45 mm gate take at a long reach. Predict with the droop model at the current gain; without a pose, at other gains."""
        base = self.w.base_B
        tried = []
        others = [v for v in (1.0, 0.35, 1.4, 0.7, 1.8, 0.0, 2.3) if abs(v - self.seed_g) > 0.12]
        if self.c.seed_retry:                # nearest first: from a calibrated FK (gain 0) the small droops before the large ones
            others.sort(key=lambda v: abs(v - self.seed_g))
        for g in [self.seed_g] + others:
            pred = droop_prior(pred0, base, *SEED_DEFAULT, gain=g)
            bp = self.per.board_pose(img, pred, trusted=False)
            tried.append(round(float(g), 2))
            if bp["ok"]:
                break
        bp["seed_tried"] = tried
        return pred, bp

    def go(self, z):
        self.w.move_tcp(self.cmd_xy, z + self.cmd_dz)

    def look(self, tag, piece=False, read=False):
        """One frame: the camera from the board (tracked from the last measurement once there is one), the TCP from the camera,
        optionally the piece (piece: read and fuse; read: read only, into self.last_read). -> (T_tcp in B or None, piece xy read or None)."""
        self.last_read = None
        img = self.w.frame(tag)
        pred = self.predict_cam()
        seed = (self.c.seed_gain > 0 or self.c.seed_retry) and self.n_fix == 0 and not self.trusted and hasattr(self.w, "base_B")
        pred0 = pred
        if seed:
            pred, bp = self.seeded_pose(img, pred0)
        else:
            bp = self.per.board_pose(img, pred, trusted=self.trusted)
        steady = None
        self.steady_good = []
        if self.c.look_frames > 1 or self.c.look_retries > 0:
            img, bp, steady = self.steady_look(tag, img, bp, pred, pred0 if seed else None)
            pred = bp.get("pred_used", pred)
        rec = {"tag": tag, "board": bool(bp["ok"]), "why": bp.get("why"), "n": bp.get("n", 0), "mode": bp.get("mode", "lattice"),
               "trusted": bool(self.trusted), "T_cam_pred": pred.round(6).tolist()}
        if seed:
            rec.update(seed_tried=bp.get("seed_tried"), T_cam_fk=pred0.round(6).tolist())
            if bp["ok"]:                     # the gain this look measured: the next seeded prediction (the place, after a long carry) uses it
                d1 = droop_prior(pred0, self.w.base_B, *SEED_DEFAULT, gain=1.0)[2, 3] - pred0[2, 3]
                if abs(d1) > 1e-4:
                    self.seed_g = float(np.clip((bp["T"][2, 3] - pred0[2, 3]) / d1, 0.0, 2.5))
                    rec["seed_gain_meas"] = round(self.seed_g, 3)
        if steady is not None:
            rec.update(steady)
        if not bp["ok"]:
            self.fails += 1
            self.log.append(rec)
            if hasattr(self.w, "on_look"):
                self.w.on_look(rec, img, bp, None, self)
            return None, None
        self.cam_fix = bp["T"] @ inv(self.w.cam_prior())
        self.n_fix += 1
        self.trusted = True                  # the next prediction starts from this measurement
        if self.c.jaw_cal and self.mode == "loop" and self.jc_on and hasattr(self.w, "jaw_mesh"):
            self.jaw_cal_step(img, bp["T"], rec)
        T_tcp = bp["T"] @ self.robot.he_fix @ self.w.T_cam_tcp
        if any(self.c.tcp_bias):
            T_tcp = T_tcp.copy()
            T_tcp[:3, 3] += np.asarray(self.c.tcp_bias, float)
        if any(self.c.grasp_bias):
            T_tcp = T_tcp.copy()
            T_tcp[:3, 3] += (T_tcp[:3, :3] @ G_FROM_TCP) @ np.asarray(self.c.grasp_bias, float)
        T_raw = T_tcp
        self.last_T_cam = bp["T"]
        if self.c.self_cal:
            T_tcp = T_tcp.copy()
            T_tcp[:3, 3] -= (T_tcp[:3, :3] @ G_FROM_TCP) @ self.robot.b_g
        self.last_T_tcp = T_tcp
        self.pose_n = getattr(self, "pose_n", 0) + 1       # board poses measured so far (pick: no_piece_seen)
        rec.update(rms_px=round(bp["rms_px"], 2), T_cam_meas=bp["T"].round(6).tolist())
        pc = None
        rot = self.c.pp_rot180
        key = "rot" if rot else "raw"
        nb = self.c.nb_read and self.mode == "loop" and bool(self.others0)
        if nb and self.held and self.nb_want and hasattr(self.per, "detect"):
            self.note_neighbours(self.per.detect(img, bp["T"], imgsz=self.c.pp_imgsz, rot180=rot), bp["T"], img.shape, rec)
        if piece or read or (self.c.log_all_reads and not self.held):
            # find_sq / find_others (run_real.hop sets them for the pick, 2026-12-16): a piece a missed grasp pushed is looked for
            # farther out (perceive.piece); the post-release and held reads keep the narrow search
            wide = dict(find_sq=getattr(self, "find_sq", 0.0), others_xy=getattr(self, "find_others", None)) if piece and not read and not self.held else {}
            pr = self.per.piece(img, bp["T"], self.piece_est, self.letter, imgsz=self.c.pp_imgsz, rot180=rot, near_sq=getattr(self, "read_sq", 0.5),
                                **wide)
            self.last_read = pr
            if pr["ok"] and pr.get("far"):
                rec["piece_found_far_sq"] = round(float(pr["d_pred_sq"]), 2)
            if nb and not self.held and getattr(self.per, "last_det", None) is not None:
                self.note_neighbours(self.per.last_det, bp["T"], img.shape, rec)
            if pr["ok"] and self.c.view_bias:
                pr["xy_raw"] = np.asarray(pr["xy"], float).copy()
                pr["xy"] = pr["xy_raw"] + self.c.view_bias * self.view_dir(bp["T"])
            if pr["ok"]:
                rec[f"piece_px_{key}"] = np.r_[pr["base_px"], pr["top_px"]].round(1).tolist()
                rec["piece_xy_meas"] = np.asarray(pr["xy"]).round(6).tolist()
                rec["piece_cls"] = pr["cls"]
                far = 0.0
                if piece and not read and self.c.read_gate and self.mode == "loop" and len(self.piece_obs) >= 2:
                    far = float(np.linalg.norm(np.asarray(pr["xy"], float) - np.asarray(self.piece_est, float)))
                if far > self.c.read_gate > 0:
                    # a gross outlier against the reads so far (the reader's own scatter is 0.6 mm; reads 1.5 mm apart are common,
                    # 3.2 mm the most in 160): left out of the estimate. (Test: a king read 6.7 mm off from above, as a knight,
                    # twice from the same pose, pulled the estimate 5 mm and the jaw closed 4.8 mm off centre.)
                    rec["read_outlier_mm"] = round(far * 1000, 2)
                elif piece and not read:
                    pc = pr["xy"]
                    self.piece_obs.append((bp["T"], np.asarray(pr["base_px"], float), np.asarray(pr["top_px"], float)))
                    # 2026-12-08 (Jack, at the rig, after two misses on e7): the piece read on EVERY frame of the look, not only the
                    # kept one, so the fit (update_piece) averages 4-5 reads; a read over 6 mm from the kept frame's is left out
                    xs = [np.asarray(pc, float)]
                    for im2, b2, _ in self.steady_good:
                        if b2 is bp:
                            continue
                        # searched around the kept frame's read (not the prediction): the same piece, also when it was found far
                        p2 = self.per.piece(im2, b2["T"], xs[0], self.letter, imgsz=self.c.pp_imgsz, rot180=rot,
                                            near_sq=getattr(self, "read_sq", 0.5))
                        if p2["ok"] and np.linalg.norm(np.asarray(p2["xy"], float) - xs[0]) <= 0.006:
                            self.piece_obs.append((b2["T"], np.asarray(p2["base_px"], float), np.asarray(p2["top_px"], float)))
                            xs.append(np.asarray(p2["xy"], float))
                    if len(xs) > 1:
                        pc = np.median(xs, axis=0)
                        rec["piece_xy_frames_mm"] = (np.array(xs) * 1000).round(2).tolist()
                else:
                    rec["read_only"] = True
            elif piece:
                rec[f"piece_why_{key}"] = pr["why"]
        self.log.append(rec)
        if hasattr(self.w, "on_look"):
            self.w.on_look(rec, img, bp, T_raw, self)
        return T_tcp, pc

    def steady_look(self, tag, img, bp, pred, pred0=None):
        """Against a detector that flickers. The arm stands still during a look, so its frames show the same scene: take frames
        until look_frames of them gave a board pose (at most look_retries more than that), and keep the frame whose camera position
        is nearest the median of them (a real frame, so the piece read and the log belong to one image). One frame without a pose no
        longer costs the look, and one odd pose no longer steers the arm. -> (img, bp, what to log: frames tried / with a pose, the
        largest distance between the poses, the frame kept)."""
        c = self.c
        name = lambda: getattr(self.w, "last_frame", None)      # noqa: E731
        tried = [(img, bp, name())]
        # speedplan 2026-12-16 (CL_LOOK_FAST=1): the first frame is enough when its camera pose is within LOOK_FAST_MM of the prediction. 487 looks of the Dec 16 games: that frame was 0.29 mm
        # (median), 1.8 mm (p99), 3.0 mm (max) from the median of the three; the extra frames cost 0.13 s of board-pose inference and 0.1 s of waiting for a fresh frame each.
        # A look without a pose, or one farther from the prediction, takes the extra frames as before.
        if os.environ.get("CL_LOOK_FAST") == "1" and bp["ok"] and pred0 is None:
            if float(np.linalg.norm(bp["T"][:3, 3] - np.asarray(pred, float)[:3, 3])) * 1000 < LOOK_FAST_MM:
                good = [tried[0]]
                self.steady_good = good
                return img, bp, {"frames": 1, "frames_ok": 1, "frames_all": [tried[0][2]], "frames_why": [], "frame": tried[0][2], "spread_mm": 0.0,
                                 "cams_mm": (bp["T"][:3, 3] * 1000).round(2)[None].tolist(), "fast": True}
        while sum(b["ok"] for _, b, _ in tried) < c.look_frames and len(tried) < c.look_frames + c.look_retries:
            im = self.w.frame(f"{tag}_f{len(tried)}")
            if pred0 is not None:            # a seeded first look: every frame may try the other gains
                p_used, b = self.seeded_pose(im, pred0)
                b["pred_used"] = p_used
            else:
                b = self.per.board_pose(im, pred, trusted=self.trusted)
            tried.append((im, b, name()))
        good = [t for t in tried if t[1]["ok"]]
        log = {"frames": len(tried), "frames_ok": len(good), "frames_all": [t[2] for t in tried],
               "frames_why": [t[1].get("why") for t in tried if not t[1]["ok"]]}
        if not good:
            return img, bp, log
        self.steady_good = good
        P = np.array([b["T"][:3, 3] for _, b, _ in good])
        k = int(np.argmin(np.linalg.norm(P - np.median(P, 0), axis=1)))
        log.update(frame=good[k][2], spread_mm=round(float(np.max(np.linalg.norm(P[:, None] - P[None], axis=2))) * 1000, 2),
                   cams_mm=(P * 1000).round(2).tolist())
        return good[k][0], good[k][1], log

    def jaw_cal_step(self, img, T_cam, rec):
        """Add the frame to the robot's jaw-outline calibration and, with enough frames at different poses, fit the camera<-gripper
        transform (jaw_cal.JawCal). A fit is used once the next one agrees with it; the correction is shrunk toward the calibration
        by its own size against the fit's accuracy, so a good calibration is left alone and a bad one is corrected. Frames come from
        one pick's way down only (pick() starts a new set, the first close ends it): the jaw's opening is then the same in all of
        them, so the moving jaw hides the same part of the gripper; the correction itself stays with the robot from move to move."""
        from jaw_cal import JawCal
        c, r = self.c, self.robot
        if r.jawcal is None:
            r.jawcal = JawCal(self.w.jaw_mesh, self.K, (img.shape[1], img.shape[0]), min_frames=c.jaw_cal_frames)
        if T_cam[2, 3] < c.jaw_cal_min_h or not r.jawcal.add(img, T_cam) or r.jawcal.n < c.jaw_cal_frames:
            return
        T0 = self.w.T_cam_gripper
        fit = r.jawcal.fit(T0, starts=c.jaw_cal_starts) if c.jaw_cal_starts > 1 else r.jawcal.fit(T0)
        out = {"ok": bool(fit["ok"]), "n": r.jawcal.n, "on": fit.get("on"), "x": fit.get("x"), "why": fit.get("why")}
        if fit["ok"]:
            D = fit["T"] @ inv(T0)
            tcp0 = self.w.T_cam_tcp[:3, 3]
            p = (D @ np.r_[tcp0, 1.0])[:3]
            out["shift_mm"] = ((p - tcp0) * 1000).round(2).tolist()
            d = float(np.linalg.norm(p - tcp0))
            # two fits in a row must agree: within jaw_cal_agree, or within a quarter of the correction itself (three fits that all
            # said "3.8 mm" but 0.7 mm apart were never used, and the calibration stayed 4.1 mm off)
            # ... and a LARGE correction is used at once: accepted fits are within 0.4 mm (median; 1.8 mm at worst) of the truth, so
            # against a calibration 2 mm or more off even one unconfirmed fit is the better guess (a king is grasped so high that
            # its way down gave one fit only, and the jaw closed 5 mm low with the calibration still 6.8 mm off)
            # ... but only the pick's FIRST fit: a later one must agree with an earlier fit of the same pick, any of them (test: two
            # fits had brought a 4.8 mm error to 0.8 mm, a third, 3.6 mm from both, was taken at once and put it back at 4.2 mm)
            # ... and the first fit only if it stands the jackknife. Of 54 first fits used at once, 52 were better and 2 worse: a
            # king's calibration went from 6.2 to 11.9 mm off and the jaw closed 10.5 mm high (test 2). Neither the edge support
            # nor the size of the shift tells those apart; leaving one frame out does (offline, 69 fits: the one bad fit moved
            # 5.5 mm, 60 of the 68 good ones under 1.5 mm). A fit that fails stays a candidate: a later one agreeing with it is used.
            tol = max(c.jaw_cal_agree, c.jaw_cal_agree_rel * d)
            # ... and whether this pick's calibration is VERIFIED (cal_ok: its first accepted fit stands the jackknife, whatever
            # its size) decides the grasp height when pick() was given two (see pick). Two fits that agree do not verify it: they
            # share all but one of their frames.
            if c.jaw_cal_any:
                first = not r.he_fits and d >= c.jaw_cal_single
                agree = any(np.linalg.norm(p - q) < tol for q in r.he_fits)
                want = not r.he_fits and getattr(self, "alt", None) is not None
                if (first or want) and c.jaw_cal_jk > 0 and hasattr(r.jawcal, "without"):
                    jk = 0.0
                    for i in range(r.jawcal.n):
                        sub = r.jawcal.without(i)
                        Ti = (sub.fit(T0, starts=c.jaw_cal_starts) if c.jaw_cal_starts > 1 else sub.fit(T0)).get("T_fit", T0)
                        jk = max(jk, float(np.linalg.norm(((Ti @ inv(T0)) @ np.r_[tcp0, 1.0])[:3] - p)))
                    out["jk_mm"] = round(jk * 1000, 2)
                    first = first and jk < c.jaw_cal_jk
                    r.cal_ok = r.cal_ok or jk < c.jaw_cal_jk
                out["verified"] = bool(r.cal_ok)
                use = first or agree
            else:
                use = d >= c.jaw_cal_single or (r.he_cand is not None and np.linalg.norm(p - (r.he_cand @ np.r_[tcp0, 1.0])[:3]) < tol)
            r.he_fits.append(p)
            if use:
                w = d * d / (d * d + c.jaw_cal_sigma ** 2)
                rv = cv2_rodrigues(D[:3, :3])
                Dw = np.eye(4)
                Dw[:3, :3], Dw[:3, 3] = cv2_rodrigues(w * rv), w * D[:3, 3]
                r.he_fix = Dw
                out.update(applied=True, w=round(w, 3))
            r.he_cand = D
        else:
            r.he_cand = None
        rec["jaw_cal"] = out

    def note_neighbours(self, det, T_cam, shape, rec):
        """The piece reader finds every piece of the frame, not the target alone: keep what it says of the neighbours. A detection
        is the neighbour it is nearest to (of all the neighbours and the target, as estimated so far) within nb_match squares; base
        and top must be inside the frame and the base not behind the jaws (the frame's lower right, as in view_count)."""
        c = self.c
        if not len(det["xy"]):
            return
        H, W = shape[:2]
        kp = np.asarray(det["kp"], float)
        bx, by, tx, ty = kp[:, 0, 0] / W, kp[:, 0, 1] / H, kp[:, 1, 0] / W, kp[:, 1, 1] / H
        ok = np.asarray(det["ok"], bool) & (bx > 0.02) & (bx < 0.98) & (by > 0.02) & (by < 0.98)
        ok &= (tx > 0.01) & (tx < 0.99) & (ty > 0.01) & (ty < 0.99) & ~((by > 0.60) & (bx > 0.30))
        xy = np.asarray(det["xy"], float) + c.view_bias * self.view_dir(T_cam)
        anchors = np.array([o[0] for o in self.others], float).reshape(-1, 2)
        if not self.held:
            anchors = np.vstack([anchors, np.asarray(self.piece_est, float)[None]])
        lim = c.nb_match * self.per.s
        got = {}
        for i in np.flatnonzero(ok):
            d = np.linalg.norm(anchors - xy[i], axis=1)
            j = int(np.argmin(d))
            if d[j] > lim or j >= len(self.others):
                continue
            if j not in got or d[j] < got[j][0]:
                got[j] = (float(d[j]), xy[i])
        for j, (_, p) in got.items():
            self.nb_reads[j].append(np.asarray(p, float))
        rec["nb_seen"] = len(got)

    def nb_update(self):
        """self.others from the told positions and the reads so far: told + w (median of the reads - told), w from the two
        accuracies (0.8 with two reads or more). A median further from the told position than the reader or the board state can
        be wrong is somebody else: left out. -> how many neighbours have reads."""
        c = self.c
        n = 0
        for j, (xy0, pz, pr) in enumerate(self.others0):
            R = np.array(self.nb_reads[j], float).reshape(-1, 2)
            if not len(R):
                continue
            med = np.median(R, axis=0)
            if len(R) >= 3:
                keep = np.linalg.norm(R - med, axis=1) < 0.003
                if keep.sum() >= 2:
                    med = np.median(R[keep], axis=0)
            xy0 = np.asarray(xy0, float)
            if np.linalg.norm(med - xy0) > 4 * c.nb_prior + 0.002:
                continue
            sm = c.nb_sigma * (1.0 if len(R) >= 2 else 1.5)
            w = c.nb_prior ** 2 / (c.nb_prior ** 2 + sm ** 2)
            self.others[j] = ((xy0 + w * (med - xy0)).tolist(), pz, pr)
            n += 1
        return n

    def replan_jaw(self, z_g, z_hover):
        """At the hover, after its looks: the jaw plan again with the target and the neighbours where they were READ (the plan
        of pick() had them where the board state says: test, 4.9 mm planned, the pawn truly 1.4 mm inside the closing jaw's way).
        A plan that still clears by clear_min stays as it is. Else the heading stays if it clears at a narrower opening (the
        widest that does); else the whole plan anew. A turn or another opening is made up here, above everything, and the hover
        is measured once more."""
        c, jp = self.c, self.jaw_plan
        if not (c.nb_read and self.mode == "loop" and jp and jp.get("roll") is not None and hasattr(self.w, "headings")
                and hasattr(self.w, "jaw_shape")):
            return
        n = self.nb_update()
        if not n:
            return
        G = np.asarray(self.piece_est, float)
        xh = [x for r_, x in self.w.headings(G, z_g) if abs(r_ - jp["roll"]) < 1e-3]
        rec = {"tag": "jaw_replan", "n": n, "clear_told_mm": None if jp.get("clear") is None else round(float(jp["clear"]) * 1000, 1)}
        new = None
        if xh:
            cl0 = self.clearance(G, z_g, self.r_g, xh[0], jp["margin"], jp["extra"], self.others)
            rec["clear_mm"] = round(float(cl0) * 1000, 1)
            if cl0 >= c.clear_min:
                new = {"roll": jp["roll"], "margin": jp["margin"], "extra": jp["extra"], "clear": cl0}
            else:
                for margin, extra in c.jaw_options:
                    cl = self.clearance(G, z_g, self.r_g, xh[0], margin, extra, self.others)
                    if cl >= c.clear_min:
                        new = {"roll": jp["roll"], "margin": margin, "extra": extra, "clear": cl}
                        break
        if new is None:
            new = self.plan_jaw(G, z_g, self.r_g, self.others, self.mode)
        turn = abs(new["roll"] - jp["roll"]) > 1e-3
        wide = abs(new["extra"] - jp["extra"]) > 1e-6
        change = turn or wide or abs(new["margin"] - jp["margin"]) > 1e-6
        self.jaw_plan = {**jp, **new}
        rec.update(roll=round(float(new["roll"]), 4), margin=new["margin"], extra=new["extra"], clear_new_mm=round(float(new["clear"]) * 1000, 1),
                   changed=bool(change))
        self.log.append(rec)
        if not change:
            return
        if turn:
            self.w.set_roll(new["roll"])
        self.w.set_grasp_offset(self.r_g + new["margin"])
        if wide and hasattr(self.w, "jaw_open"):
            self.open_now = 2 * self.r_g + new["extra"]
            self.w.jaw_open(self.open_now)
            self.robot.jawcal, self.robot.he_cand, self.robot.he_fits = None, None, []    # the jaw looks different: a new set of frames
        self.go(z_hover)
        self.servo(lambda: self.piece_est, z_hover, "hover_r", tries=2, piece=not self.piece_locked)

    def base_need(self, pz, pr):
        """The centre distance at which the held piece, standing on the board, touches a neighbour of this profile (band tops, radii)."""
        hz, hr = self.prof
        zz = np.linspace(0.0, min(float(np.max(hz)), float(np.max(pz))), 40)
        return float((np.interp(zz, hz, hr) + np.interp(zz, pz, pr)).max())

    def place_shift(self, centre):
        """Where to put the piece down, as an offset from the square's centre (B, m). A piece's base is wide and so is its
        neighbour's: on a crowded board a piece put exactly on its centre comes down ON a neighbour standing a few millimetres
        toward it (test: a bishop's base met the next pawn's 4.5 mm above the board and shoved it 2-15 mm; the jaw was 10 mm
        clear). So aim away from every neighbour whose base would come within base_gap, by at most place_shift_max."""
        c = self.c
        if not (c.base_gap > 0 and self.prof is not None and self.others):
            return np.zeros(2)
        centre = np.asarray(centre, float)
        near = [(np.asarray(o, float), self.base_need(pz, pr)) for o, pz, pr in self.others if np.linalg.norm(np.asarray(o, float) - centre) < 0.08]
        if not near:
            return np.zeros(2)
        gap0 = min(float(np.linalg.norm(o - centre)) - need for o, need in near)
        p = centre.copy()
        for _ in range(8):
            moved = False
            for o, need in near:
                v = p - o
                d = float(np.linalg.norm(v))
                if d < need + c.base_gap - 1e-5:
                    p = p + (need + c.base_gap - d) * v / max(d, 1e-6)
                    moved = True
            off = p - centre
            m = float(np.linalg.norm(off))
            if m > c.place_shift_max:
                p = centre + off * c.place_shift_max / m
            if not moved:
                break
        off = p - centre
        if np.linalg.norm(off) < 0.0003:
            off = np.zeros(2)
        gap1 = min(float(np.linalg.norm(o - centre - off)) - need for o, need in near)
        self.log.append({"tag": "place_shift", "mm": (off * 1000).round(2).tolist(), "gap_mm": round(gap0 * 1000, 2),
                         "gap_after_mm": round(gap1 * 1000, 2)})
        return off

    @staticmethod
    def view_dir(T_B_cam):
        """The horizontal direction the camera looks along (unit, B)."""
        d = np.asarray(T_B_cam)[:2, 2]
        n = np.linalg.norm(d)
        return d / n if n > 1e-6 else np.zeros(2)

    def update_piece(self, pc):
        self.piece_reads.append(pc)
        if self.c.fuse in ("fit_h", "fit_free"):
            xy, rms, which = fuse_reads(self.piece_obs, self.K, self.h_est, self.letter, rule=self.fuse_rule)
            if self.c.view_bias:             # the fit works on the pixels of all views: their mean viewing direction
                d = np.mean([self.view_dir(o[0]) for o in self.piece_obs], axis=0)
                xy = np.asarray(xy, float) + self.c.view_bias * d
            self.piece_est = self.reach_fix(xy)
            self.log[-1].update(fused_xy=np.asarray(xy).round(6).tolist(), fused_rms_px=round(rms, 2), fused_n=len(self.piece_obs),
                                fused_by=which)
        else:
            self.piece_est = self.reach_fix((np.median if self.c.fuse == "median" else np.mean)(self.piece_reads, axis=0))
        if self.reach_now:
            self.log[-1].update(reach_mm=round(self.reach_now * 1000, 2))
        if hasattr(self.w, "on_piece"):
            self.w.on_piece(self.log[-1], self)

    def reach_fix(self, xy):
        """USER 2026-12-16 at the rig (game1216f: Re2's rook on e7 missed three times, the jaw closing short of it): "Its
        undersstimating grasp distance", "Needs to reach farther". Today's logs agree: the grasp missed 18 of 49 times on ranks
        6-8 and 1 of 27 on ranks 1-5, and pieces put down on the far ranks read about 4 mm short of their square (1.7 mm near).
        So a piece read far from the arm is taken CL_REACH_MM (default 5 mm) farther out along the line from the arm's base:
        none of it within 445 mm of the base (rank 5 on the middle files and nearer), all of it from 470 mm (rank 6) on."""
        self.reach_now = 0.0
        base = getattr(self.w, "base_B", None)
        mm = float(os.environ.get("CL_REACH_MM", "5"))
        if base is None or mm == 0.0:
            return xy
        xy = np.asarray(xy, float)
        rad = xy[:2] - np.asarray(base, float)[:2]
        r = float(np.linalg.norm(rad))
        k = min(1.0, max(0.0, (r - 0.445) / 0.025))
        if r < 1e-6 or k == 0.0:
            return xy
        self.reach_now = k * mm / 1000
        out = xy.copy()
        out[:2] = xy[:2] + self.reach_now * rad / r
        return out

    def within(self, e, T_tcp, tol, along_mm=None):
        c = self.c
        along = c.tol_along_mm if along_mm is None else along_mm
        if along > 0:
            u = (T_tcp[:3, :3] @ G_FROM_TCP)[:2, 0]
            u = u / max(np.linalg.norm(u), 1e-9)
            eu = float(e[:2] @ u)
            return abs(eu) < along / 1000 and np.linalg.norm(e[:2] - eu * u) < tol and abs(e[2]) < c.z_tol
        return np.linalg.norm(e[:2]) < tol and abs(e[2]) < c.z_tol

    def servo(self, target_fn, z, tag, tol=None, tries=3, piece=False, move=True, along_mm=None, stuck_frac=0.0):
        """Measure, correct xy and height toward target_fn() (B) until within tol or out of tries. Returns the last TCP pose.
        move=False: ONE correction, and it is not driven here: it rides on the caller's next move (a move that only corrects costs
        2-3 s and one more plan boundary on the real arm). Further tries are taken only while a look gave no board pose or, with
        piece, no piece yet; their corrections replace one another."""
        tol = (self.c.tol_mm if tol is None else tol) / 1000
        T_tcp = None
        base = (np.array(self.cmd_xy, float).copy(), float(self.cmd_dz))
        prev = None                          # (the last correction, where the TCP stood when it was made): see stuck_frac
        for i in range(tries):
            T_tcp, pc = self.look(f"{tag}{i}", piece=piece)
            if pc is not None:
                self.update_piece(pc)
            if T_tcp is None:
                if FEW_STOPS:
                    # the look already took up to look_frames + look_retries frames of this scene; looking again from the same pose never found a board
                    # (0 of 71 on 2026-12-16) and costs 3.3 s: hand the failure to the caller (inward look, another stage, a fallback) now
                    self.log.append({"tag": f"{tag}_nobd_stop", "tries_left": tries - i - 1})
                    break
                continue                     # no board pose: nothing moved, take a fresh frame within the same tries
            self.moved_since_look = False    # (a look WITHOUT a pose leaves it set: the last correction is still unmeasured)
            e = np.r_[target_fn() - T_tcp[:2, 3], z - T_tcp[2, 3]]
            if move and self.within(e, T_tcp, tol, along_mm):
                break
            if stuck_frac > 0 and prev is not None:
                # 2026-12-18 (game1217a Qb7): five ~1.1 mm corrections in a row moved the arm 0.0 mm (the pan and wrist-roll servos ignore a command
                # under ~0.8 deg of where they stand, 4-7 mm of grasp point at this reach) and the command ended 4.4 mm from the arm. A small
                # correction that did nothing is not repeated: the command goes back to where the arm stands and the step-in ends.
                de_p, xy_p = prev
                n_p = float(np.linalg.norm(de_p[:2]))
                if self.c.step_stuck_min_mm / 1000 <= n_p <= self.c.step_stuck_max_mm / 1000:
                    moved = float((T_tcp[:2, 3] - xy_p) @ de_p[:2]) / n_p
                    if moved < stuck_frac * n_p:
                        self.log.append({"tag": f"{tag}_stuck", "cmd_mm": round(n_p * 1000, 2), "moved_mm": round(moved * 1000, 2), "looks": i})
                        self.cmd_xy = np.array(self.cmd_xy, float) - de_p[:2]
                        self.last_T_tcp = T_tcp
                        break
            # the deadband is per board axis: under a tighter along-the-jaw tolerance (the step-in's 1 mm) a 1 mm deadband left an error of
            # 1.0-1.4 mm on a diagonal jaw uncorrected (both components under 1 mm) and the looks ran out in place (2026-12-17)
            db = self.c.deadband_mm if along_mm is None else min(self.c.deadband_mm, 0.5 * along_mm)
            de = np.where(np.abs(e) > db / 1000, e, 0.0) * self.c.gain
            if not move:
                self.cmd_xy, self.cmd_dz = base[0] + de[:2], base[1] + de[2]
                if not piece or self.piece_obs:
                    break
                continue
            self.cmd_xy = self.cmd_xy + de[:2]
            self.cmd_dz = self.cmd_dz + de[2]
            self.go(z)
            self.moved_since_look = True
            prev = (de.copy(), T_tcp[:2, 3].copy())
            # until the next look measures it, the best knowledge of the TCP is the last measurement moved by the correction just
            # commanded (if that look then finds no board, callers used the pose from BEFORE the correction: a pawn's place in the
            # jaw was taken 1.6 mm off that way)
            T_dr = T_tcp.copy()
            T_dr[:3, 3] += de
            self.last_T_tcp = T_dr
        return T_tcp

    def dead_reckon(self, d):
        """Until a look measures it again, the TCP is the last measurement moved by the move just commanded (servo and move_side
        do this). 2026-12-21 (game1220c, 27. Bxe6#): the looks away from the target did not. The nadir look over the bishop on d5
        measured the TCP about 45 mm from the grasp and came back, and every look after it found no board: the pick took that old
        TCP for where the jaw closed ("v in the jaw +41.5 mm"), and each of the 10 places then asked for 66 mm against the 60 mm
        limit and stopped."""
        if self.last_T_tcp is not None:
            T = self.last_T_tcp.copy()
            T[:2, 3] += np.asarray(d, float)[:2]
            self.last_T_tcp = T

    def read_from_above(self, z, xy, n_reads=2):
        """2026-12-20: the piece read again with the camera straight over it (the motion of nadir_look, every piece type: a knight
        from above is 2.4 mm off, from the side after a release it was 25 mm off), at height z. Reads only: the fused estimate and
        the read gate are left alone. -> the mean xy read (board, m) or None."""
        c = self.c
        if not self.trusted:
            return None
        prev_est, prev_sq = self.piece_est, getattr(self, "read_sq", 0.5)
        self.piece_est = np.asarray(xy, float).copy()
        self.read_sq = max(prev_sq, POST_READ_SQ)
        reads = []
        try:
            d = self.piece_est - self.predict_cam()[:2, 3]
            n = float(np.linalg.norm(d))
            if n >= c.nadir_keep + 0.008:
                step = d * (1.0 - c.nadir_keep / n)
                if hasattr(self.w, "expect_offset"):
                    self.w.expect_offset(step)
                self.cmd_xy = self.cmd_xy + step
                self.go(z)
                self.dead_reckon(step)
            for i in range(n_reads):
                self.look(f"confirm{i}", read=True)
                lr = self.last_read
                if lr and lr.get("ok") and lr.get("xy") is not None:
                    reads.append(np.asarray(lr["xy"], float))
        finally:
            self.piece_est, self.read_sq = prev_est, prev_sq
        return np.mean(reads, axis=0) if reads else None

    def nadir_look(self, z, tag="nadir"):
        """The wrist camera sits 44 mm to one side of the TCP and looks 35 deg off the vertical, so from the hover it sees the piece
        obliquely: a tall piece is a long streak in the image, its base hidden behind its neighbours, and a keypoint a little off
        along that streak is millimetres on the board (queens and kings read 4-5 mm off, always along the viewing direction; it went
        straight into the grasp and the place). Seen from straight above, top and base fall on the same pixel and neither the
        height nor which keypoint is which matters. So: move the camera over the piece (to nadir_keep short of it: the nadir itself
        is at the image's top edge), read it there, come back. The two views are also a real baseline for the fusion."""
        c = self.c
        if not self.trusted:
            return
        if self.letter and self.letter.upper() in c.nadir_skip.upper():
            # a knight is the one piece that is not round: from above its head overhangs the base to one side, and the reader
            # puts the base under the middle of what it sees (dev: 2.4 mm off from above, 0.7 mm from the hover). Keep the hover
            # reads and, as after a nadir read, do not read it again from the low levels.
            if self.piece_reads and c.nadir_lock:
                self.piece_locked = True
            self.log.append({"tag": f"{tag}_skip", "letter": self.letter})
            return
        d = np.asarray(self.piece_est, float) - self.predict_cam()[:2, 3]      # camera (where it is now) -> piece, on the board
        n = np.linalg.norm(d)
        if n < c.nadir_keep + 0.008:
            return
        step = d * (1.0 - c.nadir_keep / n)
        if hasattr(self.w, "expect_offset"):
            self.w.expect_offset(step)
        self.cmd_xy = self.cmd_xy + step
        self.go(z)
        self.dead_reckon(step)
        got = 0
        # fuse_views: the hover and the look from above are two independent estimates, and their MEAN is better than one fit over
        # all the frames (115 picks of four seeds, offline (work/fuse_study.py), error median / p90 / max: one fit 0.83 / 1.55 /
        # 5.9 mm, the hover's fit alone 0.64 / 1.58 / 2.5, the reads from above alone 0.64 / 1.73 / 7.4, their mean 0.55 / 1.39 /
        # 4.2). The look from above is the one with gross errors (3 of 115: a king read as a knight, a knight's head taken for
        # its base; 4.8-8.5 mm from the hover's estimate, every other pick under 2.6): further than view_gate from the hover's
        # estimate it is left out (0.55 / 1.39 / 2.4, one pick of 115 over 2 mm instead of four).
        n0 = len(self.piece_obs)
        hov = np.asarray(self.piece_est, float).copy() if (c.fuse_views and n0) else None
        above = []
        for i in range(c.nadir_reads):
            T, pc = self.look(f"{tag}{i}", piece=True)
            if pc is not None:
                if hov is None:
                    self.update_piece(pc)
                else:
                    above.append(np.asarray(pc, float))
                got += 1
                if FEW_STOPS and hov is not None and float(np.linalg.norm(np.asarray(pc, float) - hov)) * 1000 <= NADIR_AGREE_MM:
                    self.log[-1]["agree_stop_mm"] = round(float(np.linalg.norm(np.asarray(pc, float) - hov)) * 1000, 2)   # on the look's own record: the fusion below updates log[-1]
                    break               # the view from above agrees with the hover's: a second read moves the fused estimate by half of 0.4 mm
        if above:
            del self.piece_obs[n0:]
            nad = np.mean(above, axis=0)
            far = float(np.linalg.norm(nad - hov))
            if far <= c.view_gate:
                self.piece_est = (hov + nad) / 2
            self.piece_reads.append(nad)
            self.log[-1].update(fused_xy=np.asarray(self.piece_est).round(6).tolist(), fused_by="views" if far <= c.view_gate else "hover",
                                views_apart_mm=round(far * 1000, 2), fused_n=n0)
            if hasattr(self.w, "on_piece"):
                self.w.on_piece(self.log[-1], self)
        if hasattr(self.w, "expect_offset"):
            self.w.expect_offset(-step, back=True)
        self.cmd_xy = self.cmd_xy - step
        self.go(z)
        self.dead_reckon(-step)
        self.moved_since_look = True
        self.log.append({"tag": f"{tag}_back", "reads": got, "step_mm": (step * 1000).round(1).tolist()})
        if got and c.nadir_lock:
            self.piece_locked = True

    def inward_look(self, target_fn, z, tag):
        """Over an edge square the view holds too few board corners. Look from c.edge_in toward the board centre (B origin) at the
        same height, servo there, and carry that command correction back over the target: the arm's error changes little over a
        few centimetres (it does with height, so this is done only at the hover / carry height, where nothing is in the way).
        -> the TCP measured at the inward point, or None (the command is then left as it was)."""
        c = self.c
        t = np.asarray(target_fn(), float).copy()
        n = np.linalg.norm(t)
        if n < 1e-6:
            return None
        d = -c.edge_in * t / n
        cmd0, dz0 = self.cmd_xy.copy(), self.cmd_dz
        if hasattr(self.w, "expect_offset"):
            self.w.expect_offset(d)
        self.cmd_xy = cmd0 + d
        self.go(z)
        self.dead_reckon(d)
        T = self.servo(lambda: t + d, z, f"{tag}in", tries=c.edge_tries)
        c1 = np.array(self.cmd_xy, float).copy()
        if T is None:
            self.cmd_xy, self.cmd_dz = cmd0, dz0
        else:
            self.cmd_xy = self.cmd_xy - d
        if hasattr(self.w, "expect_offset"):
            self.w.expect_offset(-d, back=True)
        self.go(z)
        self.dead_reckon(np.asarray(self.cmd_xy, float) - c1)
        self.log.append({"tag": f"{tag}in_back", "ok": T is not None, "corr_mm": ((self.cmd_xy - t) * 1000).round(2).tolist()})
        return T

    # ------------------------------------------------------------------ pick
    # ------------------------------------------------------------------ the jaw plan
    def clearance(self, G_xy, z_g, r_g, xhat, margin, extra, others):
        """Smallest gap (m) between the jaws (open by 2 r_g + extra, fixed pad `margin` off the piece, jaw axis xhat in B) and any
        neighbour, over the jaws' height bands. others: [(xy, band tops z, band radii r)] in B, metres."""
        S = self.w.jaw_shape
        key = round(2 * r_g + extra, 4)
        if key not in self._mv:
            self._mv[key] = S.moving(2 * r_g + extra)
        mv = self._mv[key]
        xhat = np.asarray(xhat, float) / np.linalg.norm(xhat)
        yhat = np.array([-xhat[1], xhat[0]])
        off = r_g + margin
        tcp = np.asarray(G_xy, float) - off * xhat
        best = np.inf
        for oxy, pz, pr in others:
            d = np.asarray(oxy, float) - tcp
            if np.hypot(*d) > 0.10:
                continue
            px, py = float(d @ xhat), float(d @ yhat)
            pz, pr = np.asarray(pz, float), np.asarray(pr, float)
            lo = np.r_[0.0, pz[:-1]]
            for (a, b), fb, mb in zip(S.bands(), S.fixed, mv):
                za, zb = z_g + a, z_g + b
                sel = (pz >= za) & (lo <= zb)
                if not sel.any():
                    continue
                rn = float(pr[sel].max())
                for box in (fb, None if mb is None else (min(mb[0], off + r_g), mb[1], mb[2], mb[3])):   # the moving jaw's sweep
                    if box is None:
                        continue
                    dx = max(box[0] - px, 0.0, px - box[1])
                    dy = max(box[2] - py, 0.0, py - box[3])
                    best = min(best, float(np.hypot(dx, dy)) - rn)
        return best

    def view_count(self, T_B_cam):
        """How many of the board's 49 inner corners the wrist camera would see from this pose: inside the frame by 3% of its size and
        not behind the jaws (the frame's lower 40%, right of 30% of its width: the fixed finger, the piece between the jaws, the
        moving jaw). The camera looks 35 deg off vertical, away from the jaw's pads: over an edge square with the wrong heading it
        looks at the table, and the loop has nothing to measure."""
        W, H = getattr(self.w, "size", (1280, 720))
        uv, z = project(T_B_cam, self.K, self.per.board_xyz(INNER))
        x, y = uv[:, 0] / W, uv[:, 1] / H
        ok = (z > 0) & (x > 0.03) & (x < 0.97) & (y > 0.03) & (y < 0.97)
        return int((ok & ~((y > 0.60) & (x > 0.30))).sum())

    def view_score(self, xy, z_hi, z_lo, roll):
        """-> (sees: enough corners from both heights, share of the corners asked for (the smaller of the two heights, at most 1),
        the two counts). True, 1.0 when the world cannot predict the camera or view_roll is off."""
        c = self.c
        if not (c.view_roll and hasattr(self.w, "cam_at")):
            return True, 1.0, None
        n = [self.view_count(self.w.cam_at(xy, z, roll)) for z in (z_hi, z_lo)]
        share = min(n[0] / c.view_hover, n[1] / c.view_low, 1.0)
        return share >= 1.0, share, n

    @staticmethod
    def view_level(share):
        """2: the camera sees enough of the board, 1: at least 60% of what is asked, 0: less (as good as blind)."""
        return 2 if share >= 1.0 else (1 if share >= 0.6 else 0)

    def plan_jaw(self, G_xy, z_g, r_g, others, mode):
        """-> dict(roll, margin, extra, clear). Loop with adapt_jaw: the widest (margin, opening) of jaw_options for which some heading
        clears every neighbour by clear_min; among those headings, first the ones whose camera sees enough of the board (view_roll),
        then the most clearance (ties: the smallest roll); else the defaults."""
        c = self.c
        self._mv = {}
        adapt = mode == "loop" and c.adapt_jaw and hasattr(self.w, "headings") and hasattr(self.w, "jaw_shape")
        if not adapt:
            plan = {"roll": None, "margin": c.margin, "extra": c.open_extra, "clear": None}
            if hasattr(self.w, "jaw_shape") and hasattr(self.w, "heading_now"):
                plan["clear"] = self.clearance(G_xy, z_g, r_g, self.w.heading_now(G_xy, z_g), c.margin, c.open_extra, others)
            return plan
        heads = self.w.headings(G_xy, z_g)
        z_hover = max(c.hover_min, self.h_est + c.hover_clear)
        views = {roll: self.view_score(G_xy, z_hover, z_g + c.pre_above, roll) for roll, _ in heads}
        # The neighbours stand where the board state says, give or take how they were put down: nobody measured them. A plan that
        # clears them by clear_min on paper does not clear them (test: 4.9 mm planned at the widest opening, the pawn truly 1.4 mm
        # INSIDE the moving jaw's way, and the close dragged it 10 mm). The target is different: the loop measures it and stands
        # the jaw around it to a millimetre, so the jaw's room around the target can be given up first. So: per opening the heading
        # as before (clears by clear_min, sees the board, then the most clearance), and of the openings the widest whose heading
        # clears by clear_want; failing that, the one with the most clearance. (Choosing the HEADING by clear_want instead cleared
        # the pawn too, but with a heading that saw less of the board: the jaw closed 4 mm high and the place went 1.3 -> 2.8 mm.)
        want = max(c.clear_want, c.clear_min)
        best_any = None
        for margin, extra in c.jaw_options:
            cand = []
            for roll, xh in heads:
                cl = self.clearance(G_xy, z_g, r_g, xh, margin, extra, others)
                cand.append((cl >= c.clear_min, self.view_level(views[roll][1]), min(cl, 0.05), -abs(roll), roll, cl))
            fits, share, cl_, _, roll, cl = max(cand)
            plan = {"roll": roll, "margin": margin, "extra": extra, "clear": cl, "view": views[roll][2]}
            key = (2 if cl >= want else (1 if fits else 0), cl_)
            if best_any is None or key > best_any[0]:
                best_any = (key, plan)
            if key[0] == 2:
                return plan
        return best_any[1]

    def plan_place_roll(self, centre, z_g, z_carry, z_low):
        """The jaw heading for the place: the pick's, unless its camera would see too little of the board over the destination; then
        the heading that sees enough (else the most), clears the destination's neighbours, and is nearest the pick's. The held piece
        turns with the jaw about its own axis: its place in the jaw does not change."""
        c, jp = self.c, self.jaw_plan
        if not (c.view_roll and jp and jp.get("roll") is not None and hasattr(self.w, "cam_at") and hasattr(self.w, "headings")):
            return
        now = self.view_score(centre, z_carry, z_low, jp["roll"])
        margin = jp.get("close", jp["margin"])
        heads = self.w.headings(centre, z_g)
        views = {roll: self.view_score(centre, z_carry, z_low, roll) for roll, _ in heads}
        # The release opens the jaw by release_extra: among close neighbours that alone can reach one (test: a pawn put between
        # five pieces, no heading clear at 10 mm, the knight next to it pushed 2 mm, and tipped when the place was off as well).
        # So, as for the pick: the widest opening of release_options for which some heading clears; else the one that clears most.
        best = None
        for rel in (c.release_options if self.others else (c.release_extra,)):
            extra = rel + 2 * max(self.r_pad - self.r_g, 0.0)
            cand, cl_now = [], None
            for roll, xh in heads:
                cl = self.clearance(centre, z_g, self.r_g, xh, margin, extra, self.others)
                sees, share, n = views[roll]
                cand.append((cl >= c.clear_min, self.view_level(share), min(cl, 0.008), -abs(roll - jp["roll"]), roll, n, cl, share))
                if abs(roll - jp["roll"]) < 1e-3:
                    cl_now = cl
            fits_now = cl_now is None or cl_now >= c.clear_min   # the pick's heading against the DESTINATION's neighbours
            top = max(cand)
            if best is None or fits_now or top[0] or top[6] > best[1][6] + 0.0005:
                best = (rel, top, cl_now, fits_now)
            if fits_now or top[0]:
                break
        rel, (fits, _, _, _, roll, n, cl, share), cl_now, fits_now = best
        self.release_extra_now = rel
        if now[0] and fits_now:
            if rel < c.release_extra:
                self.log.append({"tag": "place_roll", "release_mm": round(rel * 1000, 1), "clear_from": round(float(cl_now), 4)})
            return
        rec = {"tag": "place_roll", "from": round(float(jp["roll"]), 4), "view_from": now[2], "to": round(float(roll), 4), "view": n,
               "clear": round(float(cl), 4), "clear_from": None if cl_now is None else round(float(cl_now), 4),
               "release_mm": round(rel * 1000, 1)}
        # turn the jaw when the pick's heading would touch a neighbour here and another does not, or when both clear and the other
        # sees clearly more of the board (never give up clearance for the view)
        # ... and when nothing clears at any opening, the heading that is clearly the least in the way
        if (fits and (not fits_now or (share > now[1] + 0.1 and min(cl, 0.008) >= min(cl_now if cl_now is not None else 0.0, 0.008)))) or \
                (not fits and not fits_now and cl_now is not None and cl > cl_now + 0.001):
            self.w.set_roll(roll)
            self.jaw_plan = {**jp, "roll": roll, "place_roll": roll}
            rec["used"] = True
        self.log.append(rec)

    # ------------------------------------------------------------------ pick
    def no_piece_seen(self):
        """The hover's looks found no piece on the square. The square may be empty or the piece elsewhere (a person set it): never close on
        a square nothing was seen on. After a missed grasp of this move (after_miss, run_real.hop) the piece may stand wherever the jaw
        pushed it: the arm never goes down blind on the old spot then, CL_BLIND_OK or not (game1216l: 9 blind closes on an empty d2).
        2026-12-17 (game1217a: a false 'not made' sent the arm to b3, where nothing stood; the grasp missed twice): likewise when the wrist
        measured the board in this pick (the looks worked, they just see no piece there): CL_BLIND_OK no longer goes on blind. Only a pick
        whose looks found no board pose at all (game1210n's a8 rook) still goes on with the loop's own estimate. CL_NOPIECE_STOP=0: off."""
        if getattr(self, "after_miss", False):
            self.w.no_measurement(f"pick: no piece seen after a missed grasp, {max(0.5, getattr(self, 'find_sq', 0.0)):g} "
                                  "square around where it was read", force=True)
        if os.environ.get("CL_NOPIECE_STOP", "1") != "0" and getattr(self, "pose_n", 0) > getattr(self, "pose_n0", 0):
            self.w.no_measurement("pick: no piece seen on the square from the hover, though the wrist found the board", force=True)
        self.w.no_measurement("pick: no piece seen on the square from the hover")

    def pick(self, prior_xy, letter, h_est, z_g, mode="loop", r_g=None, others=(), r_pad=None, prof=None, alt=None):
        """Bring the open jaw around the piece believed at prior_xy (B), grasp height z_g (m). Leaves the arm at the grasp height.
        r_g: the piece's radius at the grasp height (known piece set); r_pad: the radius the fixed jaw meets first when it comes
        sideways at the piece at that height (the widest over the pads' height, 8 mm below to 6 mm above the grasp height; default
        r_g); others: the neighbours as the board state gives them.
        alt (loop): dict(z_g, r_g, r_pad) of a SECOND grasp height. Then z_g / r_g / r_pad are a LOW grip (on the slope above the
        base, under about 15 mm: the close slides the piece to the fixed pad instead of tipping it, tilt 0.1 deg against 0.4-1.2)
        and alt the grip at the waist. The low grip is lost at the lift when the piece stands 4 mm or more along the pads from the
        jaw's centre (physics sweep: 63 of 360, the waist 14 of 360; nothing is lost at 3 mm at either height), which happens when
        a hand-eye error of 5-6 mm is not corrected. So the low grip is used only if this pick's jaw-outline fit is verified by the
        end of the descent's levels (RobotState.cal_ok: its first accepted fit stands the jackknife), else the waist; and a low grip that slips, or lets the jaw close
        moved_in_jaw further at the lift, is put back and taken again at the waist. self.z_g says which was used.
        -> dict(piece_est, T_last (the last measured TCP or None), v_est (piece along the pads in the jaw, m), z_hover)."""
        c = self.c
        self.letter, self.h_est, self.z_g, self.mode = letter, h_est, z_g, mode
        self.r_g = r_g if r_g is not None else 0.0
        self.r_pad = r_pad if r_pad is not None else self.r_g
        self.gripping = False
        self.held = False
        self.piece_est, self.piece_reads, self.piece_obs = np.asarray(prior_xy, float).copy(), [], []
        self.piece_locked = False
        self.pose_n0 = getattr(self, "pose_n", 0)
        self.jc_on, self.robot.jawcal, self.robot.he_cand = True, None, None
        self.robot.he_fits, self.robot.cal_ok = [], False
        self.alt = dict(alt) if (alt is not None and mode == "loop") else None
        self.release_extra_now = c.release_extra
        self.open_now = None
        self.gap_held = None
        self.others = list(others)
        self.others0, self.nb_reads, self.nb_want = list(others), [[] for _ in others], False
        self.prof, self.place_off = prof, np.zeros(2)       # prof: the piece's own profile (band tops z, radii r; m), for place_shift
        if r_g is not None and hasattr(self.w, "set_grasp_offset"):
            self.jaw_plan = self.plan_jaw(np.asarray(prior_xy, float), z_g, r_g, others, mode)
            jp = self.jaw_plan
            if jp["roll"] is not None:
                self.w.set_roll(jp["roll"])
            self.w.set_grasp_offset(r_g + jp["margin"])
            if hasattr(self.w, "jaw_open"):
                self.open_now = 2 * r_g + jp["extra"]
                self.w.jaw_open(self.open_now)
            self.log.append({"tag": "jaw_plan", **{k: (v if v is None or isinstance(v, list) else round(float(v), 4)) for k, v in jp.items()}})
        z_hover = max(c.hover_min, h_est + c.hover_clear)
        self.z_hover = z_hover
        self.cmd_xy, self.cmd_dz = np.asarray(prior_xy, float).copy(), float(self.dz0)
        self.prior_xy = np.asarray(prior_xy, float).copy()     # where the hover stands for the first read (recenter, in descend)
        self.go(z_hover)
        return self.descend(mode, z_g, z_hover)

    def descend(self, mode, z_g, z_hover):
        """From the hover over the piece down to the grasp height (the loop measures and corrects at every level)."""
        c = self.c
        z_pre = z_g + c.pre_above
        T_last = None
        dec = bool(c.decisive and mode == "loop")
        if mode in ("hover", "loop"):
            T_last = self.servo(lambda: self.piece_est, z_hover, "hover", tries=(3 if dec else 2) if mode == "loop" else 1, piece=True, move=not dec)
            if T_last is None and mode == "loop" and c.edge_look:
                T_in = self.inward_look(lambda: self.piece_est, z_hover, "hover")
                if T_in is not None and not self.piece_obs:
                    # 2026-12-08 (g_fast2, a knight on b8): over an edge square by the base the first look sees 3 board corners, too
                    # few for a pose from FK, so the hover read no piece; the inward look then found the board (6-7 corners) and
                    # came back over the square, but nothing looked again and need_piece stopped the pick. Look again from here:
                    # tracked from the inward pose, 3 corners fit (prior / few pose; offline on that run's 9 hover frames: within
                    # 1.4 mm of the prediction, the knight read in every one) and the piece is read as from any hover
                    T_b = self.servo(lambda: self.piece_est, z_hover, "hoverB", tries=3 if dec else 2, piece=True, move=not dec)
                    T_last = T_b if T_b is not None else T_last
            if mode == "loop" and c.nadir_look:
                self.nadir_look(z_hover)
            if c.need_piece and not self.piece_obs and hasattr(self.w, "no_measurement"):
                self.no_piece_seen()
            rc = getattr(self, "recenter_m", 0.0)
            if dec and rc > 0 and self.piece_obs and not self.piece_locked and np.linalg.norm(np.asarray(self.piece_est, float) - self.prior_xy) > rc:
                # 2026-12-08 (Jack, at the rig: "don't think the pieces are always in the centre"; a knight the arm had put 7 mm off
                # b6 was missed): a piece read this far from where the hover stood was seen from the side. Hover over it and read it
                # again; the fit then has two views of it. The read gate is widened for this one look: the new view is the better one
                self.go(z_hover)
                gate, self.c.read_gate = self.c.read_gate, max(self.c.read_gate, 0.012)
                try:
                    self.servo(lambda: self.piece_est, z_hover, "hoverC", tries=1, piece=True, move=True)
                finally:
                    self.c.read_gate = gate
                self.log.append({"tag": "recenter", "from_mm": (self.prior_xy * 1000).round(2).tolist(),
                                 "piece_mm": (np.asarray(self.piece_est, float) * 1000).round(2).tolist()})
            if c.decisive and mode == "loop":
                # the piece is known now (read with the camera as the runner's hover holds it, the view PiecePose works in): lock it,
                # turn the gripper to the orientation of the grasp, and from here on only the board pose steers
                self.piece_locked = True
                if hasattr(self.w, "hold_upright") and self.w.hold_upright(self.piece_est, z_g + self.cmd_dz, z_hover + self.cmd_dz):
                    self.trusted = False               # the gripper had to turn, the camera with it: the next look builds its lattice again
                    self.go(z_hover)
                    T_last = self.servo(lambda: self.piece_est, z_hover, "hoverT", tries=2, move=False)
            if mode == "loop" and c.nb_read and self.trusted:
                self.replan_jaw(z_g, z_hover)
        if mode == "hover":
            self.go(z_g)                           # one look, one correction (servo applied it), then blind
            T_last = None
        elif mode == "loop":
            for z in (c.levels if not c.decisive else ()):      # decisive: straight to the pre-grasp height, the hover's correction rides along
                if z > z_pre + 0.006:
                    self.go(z)
                    self.servo(lambda: self.piece_est, z, f"d{int(z * 1000)}_", tries=1,
                               piece=z >= c.piece_min_z - 1e-9 and not self.piece_locked)
            if self.alt is not None and not self.robot.cal_ok:
                self.to_alt("the jaw's position is not verified")
                z_g = self.z_g
                z_pre = z_g + c.pre_above
            tight = self.tight("pick", None if self.jaw_plan is None else self.jaw_plan.get("clear"))
            self.go(z_pre)
            self.servo(lambda: self.piece_est, z_pre, "pre", tries=2 if c.decisive else 3, move=not dec)
            if self.last_T_tcp is None and hasattr(self.w, "no_measurement"):
                self.tight_end(tight)
                self.w.no_measurement("pick: no board pose before the plunge")    # the real arm stops here (the sim goes on blind)
            self.go(z_g)
            if c.final_servo:
                # the plunge from the pre-grasp height is blind and moves the TCP sideways (backlash, sag): correct again at the
                # grasp height, with the jaws already around the piece (the fixed pad is 9 mm away), then look once more
                self.servo(lambda: self.piece_est, z_g, "final", tries=2 + (c.gentle_tries if tight else 0), tol=c.final_tol_mm)
                T_last = self.last_T_tcp
                if self.moved_since_look:
                    T_chk, _ = self.look("final_chk")
                    T_last = T_chk if T_chk is not None else T_last
            else:
                T_last, _ = self.look("final")
            self.tight_end(tight)
            if c.step_in and T_last is not None and self.jaw_plan is not None and hasattr(self.w, "set_grasp_offset"):
                T_last = self.step_in(z_g, T_last)
        else:
            self.cmd_dz = 0.0
            self.go(z_g)
        v_est = 0.0
        self.u_est, self.T_close = 0.0, None
        if mode == "loop" and T_last is not None:
            eg = (T_last[:3, :3] @ G_FROM_TCP).T @ (np.r_[self.piece_est, z_g] - T_last[:3, 3])
            v_est = float(eg[1])
            self.u_est, self.T_close = float(eg[0]), T_last
        self.v_est = v_est
        return {"piece_est": self.piece_est, "T_last": T_last, "v_est": v_est, "z_hover": z_hover}

    def to_alt(self, why):
        """From here on the piece is taken at the other grasp height (pick's alt): the plan keeps its heading; its opening stays
        if the jaw clears the neighbours with it at that height, else the first that does."""
        c, alt, jp = self.c, self.alt, self.jaw_plan
        self.alt = None
        rec = {"tag": "height", "why": why, "from_mm": round(self.z_g * 1000, 1), "z_g_mm": round(alt["z_g"] * 1000, 1)}
        self.z_g, self.r_g = float(alt["z_g"]), float(alt["r_g"])
        self.r_pad = float(alt["r_pad"]) if alt.get("r_pad") is not None else self.r_g
        if hasattr(self.w, "on_height"):
            self.w.on_height(alt)
        if jp is not None and hasattr(self.w, "set_grasp_offset"):
            new = {"margin": jp["margin"], "extra": jp["extra"]}
            G = np.asarray(self.piece_est, float)
            if jp.get("roll") is not None and self.others and hasattr(self.w, "headings") and hasattr(self.w, "jaw_shape"):
                xh = [x for r_, x in self.w.headings(G, self.z_g) if abs(r_ - jp["roll"]) < 1e-3]
                if xh:
                    best = None
                    for margin, extra in [(jp["margin"], jp["extra"])] + list(c.jaw_options):
                        cl = self.clearance(G, self.z_g, self.r_g, xh[0], margin, extra, self.others)
                        if best is None:
                            best = {"margin": margin, "extra": extra, "clear": cl}
                        if cl >= c.clear_min:
                            best = {"margin": margin, "extra": extra, "clear": cl}
                            break
                    new = best
                    rec["clear_mm"] = round(float(new["clear"]) * 1000, 1)
            self.jaw_plan = {**{k: v for k, v in jp.items() if k != "close"}, **new}
            self.w.set_grasp_offset(self.r_g + new["margin"])
            if hasattr(self.w, "jaw_open"):
                self.open_now = 2 * self.r_g + new["extra"]
                self.w.jaw_open(self.open_now)
                self.robot.jawcal, self.robot.he_cand, self.robot.he_fits = None, None, []    # the jaw looks different now
        self.log.append(rec)

    def tight(self, where, clear):
        """Between close neighbours everything from the pre-grasp / pre-release height down is done gently when the plan's clearance
        is under gentle_clear: no anti-backlash overshoot (a joint that turns back first goes half a degree past its target, which
        swings the jaw and a held piece several millimetres), and more looks instead, since a correction against a joint's last
        motion is then partly lost in the gear play. It lowers what a neighbour is moved at the lift (max 1.1 / 8.1 -> 0.5 / 0.9 mm
        on seed 4). NOT what moved the pawn next to the bishop's destination by 7.6 mm (test 1), as first written here: the touch
        log showed the HELD bishop's base on the pawn's base, 4.5 mm over the board (the true base gap on the square's centre was
        -1 mm); that is place_shift's job.
        -> whether it was switched on (hand it to tight_end)."""
        c = self.c
        on = bool(self.mode == "loop" and c.gentle_clear > 0 and clear is not None and clear < c.gentle_clear and hasattr(self.w, "gentle"))
        if on:
            self.w.gentle(True)
            self.log.append({"tag": "gentle", "where": where, "clear_mm": round(float(clear) * 1000, 1)})
        return on

    def tight_end(self, on):
        if on:
            self.w.gentle(False)

    def place_clear(self, centre, z_g):
        """The clearance (m) of the jaw as it will release, at its heading now, to the destination's neighbours; None if unknown."""
        jp = self.jaw_plan
        if not (self.others and jp and jp.get("roll") is not None and hasattr(self.w, "headings") and hasattr(self.w, "jaw_shape")):
            return None
        xh = [x for r_, x in self.w.headings(centre, z_g) if abs(r_ - jp["roll"]) < 1e-3]
        if not xh:
            return None
        extra = self.release_extra_now + 2 * max(self.r_pad - self.r_g, 0.0)
        return self.clearance(centre, z_g, self.r_g, xh[0], jp.get("close", jp["margin"]), extra, self.others)

    def reclose_shift(self, gap):
        """CLOSE TWICE. The close moves the piece's neck to the fixed pad, by the pad's stand-off: 1.5-2.5 mm in practice (1 mm planned
        plus what the first-contact radius, a bound, overstates). A pawn or a rook slides there; a queen, a king, a bishop held high
        on a thin neck TIPS about its base edge instead, is clamped 3-8 deg tilted and, put down, falls back onto its base 1-3 mm
        from where the jaw holds it. (Carrying the clamped neck back does nothing: the pads hold the tilt and the base slides.)
        After one close the distance is KNOWN: the piece stood g_off + u_est from the pad and its axis is now half the jaw's
        reading from it. So open again (a tipped piece falls back upright where it stood, a slid one stays at the pad), bring the
        pad to reclose_margin from where the piece stood, and close again: the second close has almost nothing left to push.
        Contact physics, 12 pieces x 4 aim errors: tilt in the jaw 1.1 median / 3.6 p90 / 8.5 max -> 0.5 / 2.7 / 4.2 deg, the
        put-down's miss of the held position 0.85 / 2.15 / 3.3 -> 0.36 / 1.2 / 1.9 mm. -> the move (xy, B) or None."""
        c, jp = self.c, self.jaw_plan
        if not (c.reclose and self.mode == "loop" and jp and "close" in jp and self.T_close is not None):
            return None
        p = self.r_pad + jp["close"] + self.u_est - gap / 2
        rec = {"tag": "reclose", "push_mm": round(p * 1000, 2), "moved": bool(c.reclose_min < p < c.reclose_max)}
        self.log.append(rec)
        if not rec["moved"]:
            return None
        u = (self.T_close[:3, :3] @ G_FROM_TCP)[:2, 0]
        return (p - c.reclose_margin) * u / np.linalg.norm(u)

    def shift_gentle(self, d, z=None):
        """A small sideways move at the grasp height (or z) with the pad next to the piece (no overshooting approach)."""
        if hasattr(self.w, "gentle"):
            self.w.gentle(True)
        self.cmd_xy = self.cmd_xy + d
        self.go(self.z_g if z is None else z)
        if hasattr(self.w, "gentle"):
            self.w.gentle(False)
        self.moved_since_look = True
        if self.last_T_tcp is not None:
            T = self.last_T_tcp.copy()
            T[:2, 3] += d
            self.last_T_tcp = T

    def step_in(self, z_g, T_last):
        """The plunge is made with the wide plan: the fixed pad `margin` (9 mm) off the piece leaves room for the arm's error on the
        way down. Closing from there, the moving jaw pushes the piece all that way to the fixed pad, and a tall piece held at a narrow
        neck does not slide: it turns about its base edge (tilt ~ push / contact height: a bishop 13 deg, a queen 16 deg), is clamped
        tilted and is put down 6-9 mm off or falls. So with the jaws around the piece and the loop still measuring, bring the fixed
        pad to close_margin off the piece (the grasp point moves; the same command now means the pad next to the piece), correct, and
        only then close. gentle(): no overshooting approach moves while the pad is this close.
        2026-12-17: the correction is held to step_tol_along_mm ALONG the jaw axis (the rig's decisive tol_along_mm of 6 mm would accept a pad
        up to 6 mm from where the step-in put it, more than the whole margin). -> the last measured TCP."""
        c, jp = self.c, self.jaw_plan
        if c.close_margin >= jp["margin"]:
            return T_last
        step = (self.r_g + jp["margin"]) - (self.r_pad + c.close_margin)
        if c.step_clear_mm > 0 and jp.get("clear") is not None and float(jp["clear"]) < step + c.step_clear_mm / 1000:
            # the moving jaw goes `step` further out with the fixed pad (step_narrow off): a neighbor the plan clears by less is pushed
            # (twin, 8 neighbors: a rook stepped in by 4.5 mm pushed one 5.6 mm). Close from the wide plan instead.
            self.log.append({"tag": "step_skipped", "step_mm": round(step * 1000, 2), "clear_mm": round(float(jp["clear"]) * 1000, 1)})
            return T_last
        if hasattr(self.w, "gentle"):
            self.w.gentle(True)
        if c.step_narrow and step > 0 and self.open_now is not None and hasattr(self.w, "jaw_open"):
            # The jaw plan cleared the neighbours with the jaw as it comes down: fixed pad `margin` off the piece. Stepping in with
            # the jaw at that opening carries the MOVING jaw the step's length further out, where nothing was checked (test: a
            # knight's neighbour, 5 mm clear in the plan, was pushed 10 mm). So narrow the jaw by the step first: the moving pad
            # stays where the plan put it. The jaw-outline calibration stops here: it needs one opening in all its frames.
            self.open_now = self.open_now - step
            self.w.jaw_open(self.open_now)
            self.jc_on = False
            self.log.append({"tag": "narrow", "step_mm": round(step * 1000, 2), "open_mm": round(self.open_now * 1000, 2)})
        sh = m0 = None
        if c.step_push and hasattr(self.w, "offset_shift") and hasattr(self.w, "tcp_B"):
            sh = np.asarray(self.w.offset_shift(self.r_pad + c.close_margin), float)[:2]     # how far the TCP has to move for this offset change
            m0 = np.asarray(self.w.tcp_B(raw=True), float)[:2, 3].copy()
        self.w.set_grasp_offset(self.r_pad + c.close_margin)
        self.jaw_plan = {**jp, "close": c.close_margin}
        self.last_T_tcp = None
        self.go(z_g)
        if sh is not None and float(np.linalg.norm(sh)) >= 0.002:
            # 2026-12-18 (game1217a Qb7, and the same in the next two picks): this move is a 0.7 deg turn of the pan, under what its servo
            # executes: the arm stayed, the first look found it a whole step short, and the correction after that made the step (a look
            # later, ~1 s). The encoders show it at once: push the rest of it past the deadband in the same move sequence.
            m1 = np.asarray(self.w.tcp_B(raw=True), float)[:2, 3]
            frac = float((m1 - m0) @ sh) / float(sh @ sh)
            if frac < 0.3:
                self.log.append({"tag": "step_move_stuck", "step_mm": round(float(np.linalg.norm(sh)) * 1000, 2), "frac": round(frac, 2)})
                self.cmd_xy = np.array(self.cmd_xy, float) + sh * (1.0 - max(frac, 0.0)) * c.step_push_gain
                self.go(z_g)
        self.servo(lambda: self.piece_est, z_g, "step", tries=c.step_tries, tol=c.final_tol_mm, along_mm=c.step_tol_along_mm or None,
                   stuck_frac=c.step_stuck_frac)
        T = self.last_T_tcp
        if T is not None and self.moved_since_look:
            T_chk, _ = self.look("step_chk")
            T = T_chk if T_chk is not None else T
        if hasattr(self.w, "gentle"):
            self.w.gentle(False)
        return T if T is not None else T_last

    def plunge_offset(self):
        """Back to the wide plan (before a retry's descent)."""
        if self.jaw_plan is not None and "close" in self.jaw_plan:
            self.jaw_plan = {k: v for k, v in self.jaw_plan.items() if k != "close"}
            self.w.set_grasp_offset(self.r_g + self.jaw_plan["margin"])

    # ------------------------------------------------------------------ grasp
    def grasp(self):
        """Close the jaw at the grasp height, lift to the carry height over the source, and (loop, grip_check) check the grip: the jaw
        stalled on something; it did not close further over the first lift_check of the lift (a piece sliding out lets it close); from
        the carry height the piece no longer stands on its square. A failed grip is opened and tried again from the hover (retries).
        -> dict(ok (believed held), tries, why)."""
        c, mode = self.c, self.mode
        z_carry = max(c.carry_min, self.z_g + c.carry_above)
        check = mode == "loop" and c.grip_check and hasattr(self.w, "jaw_close")
        out = {"ok": True, "tries": 0, "why": []}
        if not hasattr(self.w, "jaw_close"):
            return out
        for k in range(1 + (c.retries if check else 0)):
            out["tries"] = k + 1
            rd = self.w.jaw_close(c.close_gap)
            self.gripping, self.jc_on = True, False
            if rd.get("stalled"):
                d = self.reclose_shift(float(rd["gap"]))
                if d is not None:
                    op = float(rd["gap"]) + c.reclose_open
                    if c.step_narrow and self.open_now is not None:      # the moving pad no further out than before the close
                        op = max(min(op, self.open_now - float(np.linalg.norm(d))), float(rd["gap"]) + 0.002)
                    self.w.jaw_open(op, "reopened")
                    self.gripping = False
                    self.shift_gentle(d)
                    rd = self.w.jaw_close(c.close_gap, True)
                    self.gripping = True
            self.gap_held = float(rd["gap"]) if rd.get("stalled") else None
            rec = {"tag": f"close{k}", "gap_mm": round(rd["gap"] * 1000, 2), "stalled": bool(rd["stalled"])}
            why = None
            if check and not rd["stalled"]:
                why = "jaw closed on nothing"
            self.go(self.z_g + c.lift_check)
            if why is None and check:
                g2 = self.w.jaw_reading()
                rec["gap_lift_mm"] = round(g2 * 1000, 2)
                self.gap_held = float(g2)
                if g2 < rd["gap"] - 0.0012:
                    # the jaw closed further while lifting. Still clearly open (stalled on something): the piece settled in the
                    # jaw (pads that bit the top of a base collar slide onto the stem above it: 14 -> 10 mm on a rook) and is
                    # held; opening the jaw up here would drop it from the carry height (it did). Closed to the stop: it is gone.
                    if "stop" in rd and g2 > rd["stop"] + 0.0015:
                        rec["settled_mm"] = round((rd["gap"] - g2) * 1000, 2)
                        if self.alt is not None and k < c.retries and rd["gap"] - g2 > c.moved_in_jaw:
                            # a low grip that settles has slid on the slope: where the piece is in the jaw is no longer known (a
                            # rook that settled 3.9 mm was put down 8.1 mm off). It is still held: back down before the jaw opens.
                            why = "the piece moved in the jaw while lifting"
                    else:
                        why = "jaw closed further while lifting (slipped)"
            if why is not None and why.startswith("the piece moved"):
                self.go(self.z_g)
            else:
                self.go(z_carry)
            if why is None and check:
                self.look(f"lift{k}", read=True)
                pr = self.last_read
                if pr is not None and pr.get("ok"):
                    dist = float(np.linalg.norm(np.asarray(pr["xy"]) - self.piece_est))
                    rec["left_on_board_mm"] = round(dist * 1000, 1)
                    if dist < 0.008:
                        why = "the piece still stands on its square"
            rec["why"] = why
            self.log.append(rec)
            if why is None:
                out["ok"] = True
                break
            out["ok"] = False
            out["why"].append(why)
            if k == (c.retries if check else 0):
                break
            # retry: open, back up over the piece, measure it again and come down
            wide = 2 * self.r_g + self.jaw_plan["extra"]
            narrow = c.step_narrow and self.open_now is not None and self.open_now < wide
            self.w.jaw_open(self.open_now if narrow else wide)      # next to the piece: no wider than the neighbours were checked for
            self.gripping = False
            self.plunge_offset()
            self.go(self.z_hover)
            if narrow:
                self.w.jaw_open(wide)
            self.open_now = wide
            self.jc_on = False
            self.piece_reads, self.piece_obs = [], []          # the piece may have moved: only fresh reads
            self.piece_locked = False
            if self.alt is not None:
                self.to_alt("the low grip did not hold")
            self.servo(lambda: self.piece_est, self.z_hover, f"rhover{k}_", tries=2, piece=True)
            self.descend(mode, self.z_g, self.z_hover)
        self.held = out["ok"]
        return out

    # ------------------------------------------------------------------ place
    def place(self, centre, z_g, v_est, mode="loop"):
        """Carry the held piece (grasped z_g above its base, on the fixed pad, v_est along the pads) over `centre` (B) and down to the
        release height. Leaves the arm there. -> dict(o_est, z_carry)."""
        c = self.c
        self.held = True
        centre = np.asarray(centre, float)
        margin = self.jaw_plan.get("close", self.jaw_plan["margin"]) if self.jaw_plan else STANDOFF
        seat = None
        if c.seat_from_gap and mode == "loop" and self.jaw_plan and self.gap_held is not None:
            # Where the piece sits in the jaw, measured instead of modelled: a round piece clamped between two flat pads has its
            # axis midway between them, so it is HALF THE JAW'S READING from the fixed pad (dev: 0.2 mm median, 0.55 p90). The
            # model (the piece's first-contact radius on the pad) was 2 mm off whenever the pads ended on another part of the
            # piece than planned: a small pawn's collar slipping under the pad tip, a rook settling from its collar onto the stem.
            # ... A reading is the piece's if it is near the model, OR (seat_span) anywhere between the piece's radius at the grasp
            # height and its widest under the pads: test 3, a pawn's pads bit the top of its base (9.7 mm), slid onto the stem
            # at the lift (the jaw closed 6.1 mm further: a reading of 5.3 mm, the truth 5.6), the reading was 4.4 mm from the
            # model, so "not the piece", and with every look right the pawn was put down 5.3 mm off across the jaw.
            model = self.r_pad if "close" in self.jaw_plan else self.r_g
            half = self.gap_held / 2
            if abs(half - model) < c.seat_max_dev or (c.seat_span > 0 and min(self.r_g, self.r_pad) - c.seat_span < half
                                                      < max(self.r_g, self.r_pad) + c.seat_span):
                seat = half
                margin = margin + model - seat
        # The base is z_g below the neck: along the gripper's own axis? The long arm sags, the gripper leans 2-5 deg, and the piece
        # does NOT lean with it: it stood upright on the board when the pads closed on its neck (they hold a waist at one height:
        # nothing turns it), and it turns with the jaw from then on. So its base is z_g * (the gripper's lean AT THE CLOSE) from
        # where the gripper's axis points: 2 mm for a king. Physics alone, gripper tilted 3 deg either way about either axis: the
        # piece rests 0.3-0.8 mm (median) from under its neck, 1.0-1.3 mm from the axis point. In the loop with close twice
        # (31 dev episodes, work/axis3.py, offline): the miss regressed on this term has slope 1.13 across the jaw and 0.86
        # along the pads (1 = upright, 0 = along the axis); place median / p90 / max 1.28 / 2.07 / 3.68 mm with the axis,
        # 0.75 / 2.11 / 3.12 across only, 0.84 / 1.70 / 2.21 both ways. Queens are the exception along the pads (slope 0.03, 5
        # episodes of 2 scenes, unexplained): mode 3 leaves queens and kings as they were there.
        lean, lean_y = 0.0, 0.0
        if c.place_upright and mode == "loop" and self.T_close is not None:
            dn = z_g * (self.T_close[:3, :3].T @ np.array([0.0, 0.0, -1.0]))
            lean = float(dn[0])
            if c.place_upright == 2 or (c.place_upright == 3 and (self.letter or "?").upper() not in "QK"):
                lean_y = float(dn[1])
        o_est = np.array([margin + lean, v_est + lean_y, z_g])      # the piece base in the grasp-point frame (TCP axes: x = -gripper x)
        self.log.append({"tag": "seat", "gap_mm": None if self.gap_held is None else round(self.gap_held * 1000, 2),
                         "seat_mm": None if seat is None else round(seat * 1000, 2), "x_mm": round(float(margin) * 1000, 2),
                         "lean_mm": round(lean * 1000, 2), "lean_y_mm": round(lean_y * 1000, 2)})
        self.last_T_tcp = None
        self.trusted = False      # a long move: the FK error at the destination differs; the first look builds the lattice

        def R_tcp():
            return self.last_T_tcp[:3, :3] if self.last_T_tcp is not None else self.w.R_tcp_nominal()

        aim = centre.copy()       # where the base goes: the square's centre, unless a neighbour's base is in the way (place_shift)

        def tcp_target():
            return aim - (R_tcp() @ o_est)[:2]             # puts the piece's base (TCP + R o) on the aim

        z_carry = max(c.carry_min, z_g + c.carry_above)
        z_place = z_g + c.place_above
        tight = False
        if mode == "loop":
            self.plan_place_roll(centre, z_g, z_carry, z_place + c.place_pre_above)
        self.cmd_xy, self.cmd_dz = centre.copy(), float(self.dz0)
        self.go(z_carry)
        self.cmd_xy, self.cmd_dz = tcp_target(), float(self.dz0)
        self.go(z_carry)
        if mode in ("hover", "loop"):
            self.nb_want = True
            T_tcp = self.servo(tcp_target, z_carry, "phover", tries=2 if mode == "loop" else 1, move=not (c.decisive and mode == "loop"))
            if T_tcp is None and mode == "loop" and c.edge_look:
                T_tcp = self.inward_look(tcp_target, z_carry, "phover")
            self.last_T_tcp = T_tcp
            if mode == "loop" and c.nb_read and self.others0 and self.nb_update():
                # the destination's neighbours have been seen now: the heading and the aim again, with where they stand
                roll0 = (self.jaw_plan or {}).get("roll")
                self.plan_place_roll(centre, z_g, z_carry, z_place + c.place_pre_above)
                self.place_off = self.place_shift(centre)
                turned = roll0 is not None and abs(self.jaw_plan.get("roll") - roll0) > 1e-3
                if turned or np.linalg.norm(self.place_off) > 0:
                    aim[:] = centre + self.place_off
                    if turned:                 # the measured orientation is the old heading's: start from the nominal one again
                        self.last_T_tcp = None
                        self.cmd_xy, self.cmd_dz = tcp_target(), 0.0
                    else:
                        self.cmd_xy = self.cmd_xy + self.place_off
                    self.go(z_carry)
                    T_tcp = self.servo(tcp_target, z_carry, "phover_r", tries=2)
                    self.last_T_tcp = T_tcp if T_tcp is not None else self.last_T_tcp
        if mode == "loop":
            for z in (() if c.decisive else c.levels):
                if z > z_place + 0.01:
                    self.go(z)
                    T_tcp = self.servo(tcp_target, z, f"pd{int(z * 1000)}_", tries=1)
                    self.last_T_tcp = T_tcp if T_tcp is not None else self.last_T_tcp
            if c.nb_read and self.others0 and self.nb_update():
                self.place_off = self.place_shift(centre)        # once more with the reads from the way down (the ppre looks go there)
                aim[:] = centre + self.place_off
            tight = self.tight("place", self.place_clear(aim, z_g))
            self.go(z_place + c.place_pre_above)
            T_tcp = self.servo(tcp_target, z_place + c.place_pre_above, "ppre", tries=2 if c.decisive else 3, move=not c.decisive)
            self.last_T_tcp = T_tcp if T_tcp is not None else self.last_T_tcp
            if self.last_T_tcp is None and hasattr(self.w, "no_measurement"):
                self.tight_end(tight)
                self.w.no_measurement("place: no board pose before the release")
        self.nb_want = False
        self.go(z_place)
        if mode == "loop" and c.final_servo:
            self.servo(tcp_target, z_place, "pfinal", tries=(1 if c.decisive else 2) + (c.gentle_tries if tight else 0), tol=c.final_tol_mm)
        self.tight_end(tight)
        if hasattr(self.w, "jaw_open"):
            rel = self.release_extra_now if mode == "loop" else c.release_extra
            self.w.jaw_open(2 * max(self.r_g, self.r_pad) + rel)
            self.gripping = False
            if mode == "loop":
                self.release_back(aim, z_place)
        self.gripping = False
        return {"o_est": o_est, "z_carry": z_carry, "aim_off": self.place_off}

    def release_back(self, centre, z):
        """After the jaw opens the FIXED pad still touches the piece's neck: lifting straight up drags it along the piece and over a
        wider crown (physics: the piece moved up to 1.3 mm at the lift, 4 mm when it had been pressed on the board; a king
        leaning on the pad went 3.8 mm). So first step the fixed pad off the piece, toward its own side, as far as the
        neighbours there allow (halving), then lift: 0.1 mm at most."""
        c = self.c
        rel = self.release_extra_now
        b = min(c.release_back, rel - 0.001)        # the moving pad comes this much closer to the piece: keep 1 mm
        if b <= 0:
            return
        R = self.last_T_tcp[:3, :3] if self.last_T_tcp is not None else self.w.R_tcp_nominal()
        u = (R @ G_FROM_TCP)[:2, 0]
        u = u / np.linalg.norm(u)
        jp = self.jaw_plan or {}
        margin, extra = jp.get("close", jp.get("margin", STANDOFF)), rel + 2 * max(self.r_pad - self.r_g, 0.0)
        while b > 0.0009 and self.others and self.clearance(centre, self.z_g, self.r_g, u, margin + b, extra, self.others) < c.clear_min:
            b /= 2
        ok = b > 0.0009
        self.log.append({"tag": "release_back", "mm": round(b * 1000, 1) if ok else 0.0})
        if ok:
            self.shift_gentle(-b * u, z)

    def post_look(self, centre, z_up):
        """After the release: back up and read where the piece stands (the same reader and fusion as the pick). Its miss across the
        jaw (gripper x) is the camera-to-seat error: along the pads the hand-eye error cancels (the pre-close estimate of the offset
        carries the same error), across them it does not (the push grasp seats the piece on the fixed pad whatever the estimate).
        With self_cal a running mean of it is subtracted from every later TCP measurement. -> dict or None."""
        T_rel = self.last_T_tcp
        self.held = False
        self.piece_est, self.piece_obs, self.piece_reads = np.asarray(centre, float).copy(), [], []
        # low first, then up: the arm comes from the release height and ends at z_up. (Until 2026-12-07 it went up to z_up and back down
        # to 65 mm, and the runner's move home started with parts of the gripper at 48-52 mm, under its height floor over the board.)
        z_low = max(0.065, self.h_est + 0.020)       # a tall piece is read from above its head, not from between the jaws
        # 2026-12-16 (game1216j: the queen set down between e2 and f2 was not found within half a square of e2, this returned None, and
        # nothing put it right): the piece is looked for up to POST_READ_SQ of a square from the center (its neighbors stand a square away)
        prev_sq = getattr(self, "read_sq", 0.5)
        self.read_sq = max(prev_sq, POST_READ_SQ)
        try:
            for i, z in enumerate((z_low, z_up) if z_low < z_up - 0.004 else (z_up,)):
                self.go(z)
                self.look(f"post{i}", piece=True)
                if FEW_STOPS and i == 0 and z_low < z_up - 0.004 and self.piece_obs and self.last_read and self.last_read.get("ok"):
                    d_ = float(np.linalg.norm(np.asarray(self.last_read["xy"], float) - np.asarray(centre, float))) * 1000
                    if d_ <= POST_AGREE_MM:       # seen, and standing on its square: the second look would only repeat it. Go up without it.
                        self.log.append({"tag": "post_agree_stop", "from_center_mm": round(d_, 2)})
                        self.go(z_up)
                        break
        finally:
            self.read_sq = prev_sq
        if not self.piece_obs or T_rel is None:
            return None
        xy, rms, which = fuse_reads(self.piece_obs, self.K, self.h_est, self.letter, rule=self.fuse_rule)
        E = xy - np.asarray(centre, float)
        conf = None
        if POST_CONFIRM_MM < 0 or (POST_CONFIRM_MM > 0 and float(np.linalg.norm(E)) * 1000 >= POST_CONFIRM_MM):
            side = np.asarray(xy, float).copy()
            try:
                above = self.read_from_above(z_up, side)
            except Exception as ex_c:      # noqa: BLE001  the check must never stop a move: the side read stands
                if "Safety" in type(ex_c).__name__ or "E-STOP" in str(ex_c):
                    raise                  # an e-stop or a safety stop is never swallowed
                above = None
                self.log.append({"tag": "post_confirm_error", "error": f"{type(ex_c).__name__}: {ex_c}"[:200]})
            xy, verdict = confirm_choice(side, above, POST_CONFIRM_AGREE_MM / 1000)
            E = xy - np.asarray(centre, float)
            conf = {"verdict": verdict, "side_err_mm": ((side - np.asarray(centre, float)) * 1000).round(2).tolist(),
                    "above_err_mm": None if above is None else ((np.asarray(above, float) - np.asarray(centre, float)) * 1000).round(2).tolist()}
            self.log.append({"tag": "post_confirm", **conf})
        e_g = (T_rel[:3, :3] @ G_FROM_TCP).T @ np.r_[E, 0.0]
        r = self.robot
        out = {"seen_xy": np.asarray(xy).round(6).tolist(), "seen_err_mm": (E * 1000).round(2).tolist(), "e_g_mm": (e_g * 1000).round(2).tolist(),
               "b_g_before_mm": (r.b_g * 1000).round(2).tolist(), "n": len(self.piece_obs)}
        if conf is not None:
            out["confirm"] = conf
        if self.c.self_cal:
            k = max(1.0 / (r.n + 1), 0.25)
            r.b_g[0] -= k * e_g[0]
            r.n += 1
            out["b_g_after_mm"] = (r.b_g * 1000).round(2).tolist()
        return out
