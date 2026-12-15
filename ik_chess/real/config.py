"""Run configuration, one JSON file (default calib/ik_real.json). Every field has a safe default."""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field
from pathlib import Path

from .paths import ROOT


@dataclass
class Config:
    # --- robot ---
    port: str = "/dev/ttyACM0"
    robot_id: str = "follower"             # lerobot calibration id (lerobot-calibrate)
    arm: str = "long"                      # MJCF variant of the twin: stock | long
    robot_color: str = "black"             # explicit: which side the robot plays (rank 8 / rank 1 nearest the arm)
    max_relative_target_deg: float = 6.0   # lerobot's own per-command clamp (second layer under ours)
    servo_gains: dict = None               # {joint: [P, D]} written at every connect, read back (driver._apply_gains); None: LeRobot's 16 / 32. Long arm: P 32 / D 64 on lift + elbow (12-03 run 200940: at P 16 the 6 deg goal cap gives ~32 % torque, the elbow needs ~37 % to hold the forearm out; a limp connect writes 16 / 32 back, 2026-12-04 power cut)
    gripper_map: str = "raw"               # joint_bridge: "raw" ticks, or "percent" (closed->closed) if the jaw was homed elsewhere
    gripper_offset_deg: float = 0.0        # model jaw angle = real reading - this (a real gripper that reads more open than the model at the same width)
    # --- cameras (index or path); the diagonal camera is optional ---
    cam_overhead: str | None = "0"
    cam_diagonal: str | None = None
    cam_wrist: str | None = "2"
    cam_size: tuple = (1280, 720)
    # --- files ---
    board_model: str = str(ROOT / "calib" / "board_model.json")
    intrinsics_dir: str = str(ROOT / "calib")
    extrinsics_overhead: str = str(ROOT / "calib" / "extrinsics_overhead.json")
    hand_eye: str = str(ROOT / "calib" / "wrist_hand_eye.json")
    joint_residual: str = str(ROOT / "calib" / "joint_residual_deg.json")
    vla_calib: str | None = None           # Kripner's so101_follower_calib.json (default: inside vla-chess)
    # --- scene (metres); trays/clock are TAUGHT (`teach`) or measured, defaults come from Layout ---
    setup: dict = field(default_factory=dict)   # see boardlayout.layout_from_board_model
    # --- limits (the independent safety layer) ---
    joint_margin_deg: float = 1.0          # keep this far inside the model joint range AND the arm's calibrated range
    wrist_stop_margin_deg: float = 3.0     # the planner keeps wrist_flex at least this far from its stop (pushing into a stop saturates the load: overload protection, which may LATCH, #141); tilts the gripper instead
    torque_limit_expected: dict = field(default_factory=lambda: {"shoulder_pan": 1000, "shoulder_lift": 1000, "elbow_flex": 1000, "wrist_flex": 1000, "wrist_roll": 1000})   # pre-flight: live Torque_Limit per servo (the gripper is not checked)
    pan_backlash_deg: float = 0.0          # swivel play, each way (deg): >0 = the arm trails the servo by this much in the last direction of motion;
                                           # the driver then leads the servo by it (2026-12-05: 80 hand touches on the 42 mm board fit 0.67-0.74)
    planner_margin_deg: float = 0.11       # extra margin for the PLANNER only, so its smoothed paths stay inside the safety limits
    wrist_roll_max_deg: float | None = None  # upper wrist-roll limit for planner AND safety (planner frame, deg): a backstop
                                           # for the wrist camera housing (real/wrist_housing.py); None = the model's range
    shoulder_lift_max_deg: float | None = None  # upper shoulder_lift limit for planner AND safety (planner frame, deg): +75 on the LONG follower (#300, the folded corner touches the spring-pin hardware at 90);
                                           # None = the model's range
    shoulder_lift_min_deg: float | None = None  # lower shoulder_lift limit for planner AND safety (planner frame, deg): -17 on Jack's long follower (2026-12-03: the 70 mm spring bows and pops below
                                           # about -20 deg, far above the -55 floor the planner assumes); None = the model's range
    max_roll_range_deg: float = 0.0        # refuse a plan whose wrist roll travels more than this (peak to peak) in one move: the wrist camera's USB cable rides on the gripper and a 230 deg swing wraps or pulls it (#407). 0 = off; a LONG arm defaults to 180
    control_hz: float = 0.0                # replay command rate: 0 = one command per plan tick (the period stretches when the run is slowed: x0.2 = 10 Hz steps);
                                           # e.g. 60 = a fixed 60 Hz, the schedule interpolated between the plan's ticks (smoother on the slowed long arm)
    max_step_deg: float = 3.0              # max joint change per 20 ms tick
    max_speed_rad_s: float = 1.6           # max commanded joint speed at time_scale 1
    workspace_xy_m: tuple = (-0.30, 0.30, 0.02, 0.42)     # x_min, x_max, y_min, y_max of the TCP
    workspace_z_m: tuple = (0.002, 0.30)   # TCP z above the table
    track_tol_deg: float = 10.0            # |measured - commanded| above this for track_time_s aborts
    track_time_s: float = 0.6
    joint_speed_dps: tuple = ()            # 5 per-joint speed caps in deg/s (0 = none), from the speeds the team MEASURED the real joints to follow; () = off (NOT validated: any speed above these is untested on the arm)
    sag_gain_rad_per_nm: tuple = ()        # sag pre-compensation (#141/#142): command = planned + gain * gravity torque at the planned pose, 5 joints; () = off. Fitted on runs/20261121_134027 (scripts/nov21_sag_fit.py)
    sag_fit_camera_kg: float = 0.0         # wrist-camera mass (kg) of the gravity-torque model the sag gains were fitted against (#314). 0 = the fit model has no camera: the held-out hover run is predicted to 1.3 mm at 0 g, 2.0 mm at about 19 g and 2.6 mm at the twin's 35 g estimate (docs/SAG_CAMERA_MASS.md). Refit the gains (scripts/nov21_sag_fit.py) if you change it
    sag_mode: str = "height"               # 'full' (cancel the predicted height AND sideways sag) or 'height' (cancel only the height: the sideways prediction is the weak part)
    sag_compensation: bool = False         # the runner flag: OFF until the team has run a hover session with it ON and the residual is in (the gains are a fit to one session)
    timing: str = "off"                    # "topp": per-segment time-optimal timing under the real limits (real/timing.py, #147); "off": the planner's plan, slowed as a whole by retime(). Default OFF until validated.
    timing_acc_rad_s2: float = 4.0         # per-joint acceleration cap of the timing (assumed)
    servo_model: str = "tracking"          # the servo tracking model behind every prediction (timing guards, expected lag, predicted clearance): "tracking" = FIT189 (#189: hysteresis + gravity droop + velocity lag, fitted on the 25 clean logged runs), "dir_gain" = the older direction-dependent gain model
    timing_uncertainty_mm: float = 1.0
    timing_jaw_scale: float = 0.25         # gripper-only stretches keep the planner's duration / this (the scale the grasp logic was fitted at)
    expect_servo_lag: bool = False         # pacing / cross-track reference = the plan minus the servo model's expected droop (default OFF until on-arm data validates the model; with it off the reference is the plan minus the standing offset at the start)
    predicted_clearance: bool = False      # the planner also runs its collision check on the servo-model-PREDICTED path (droop + lag): Plan.clear_pred_m (validation)
    drift_warn_mm: float = -1.0            # LOG-ONLY warning when the measured high-passed deviation exceeds the servo model's prediction by this many mm for drift_warn_s. -1 = the arm's default (stock 12, others off); 0 = off. It never stops the arm.
    lift_check: bool = True                # LOG-ONLY wrist-camera check during the lift ('lift_check' event: is the piece still between the jaws?). Never stops the arm; 0/False = off (lift_check.py)
    drift_warn_s: float = 0.5
    stall_guard_mm: float = 0.0            # hold and abort when the high-passed deviation (1 s) exceeds this many mm (0 = off): separates a stalled joint (56-88 mm in the 130855 log) from real droop and lag (<= 25 mm on every clean logged run); recommended 40 for the stock rig once validated
    stall_margin: float | None = None             # #538 reach cap: before a plan runs, its high-passed deviation under the fitted servo lag model (timing.stall_scale) is predicted and the replay is slowed until the peak is under this fraction of stall_guard_mm. The 40 mm limit is NOT changed. None = 0.70 for the long arm, OFF (0) for the stock arm (its model FIT189 was never scored on this metric and clean stock runs reach 25 mm); 0 = off; inactive while stall_guard_mm = 0. Near-piece limits (near_piece_floor_mm > 0, off by default and on the rig) are NOT planned for
    near_piece_floor_mm: float = 0.0       # near-piece guard: abort when the high-passed deviation in near-piece phases exceeds max(this, half the planned clearance); 0 = OFF (the logs show 12-17 mm of high-passed deviation near the board on clean runs: 5 mm would false-abort every grasp)
    pace_mm: float = 3.0                   # synchronised slowdown: pace when the TCP / a distal geom is further than min(this, half the planned clearance) off the planned configuration at the schedule time (0 = off)
    cross_track_mm: float = 10.0           # hard backstop: hold and abort when the TCP or a distal geom is this far off the planned configuration
    pace_floor_mm: float = 1.0             # the bound never drops below this (a grasp is planned at ~0 clearance to its own piece)
    pace_min_rate: float = 0.1             # the schedule never runs slower than this fraction of the plan
    pace_giveup_s: float = 3.0             # still over the bound after this long at the minimum rate: abort (the arm is blocked, not slow)
    hold_correction_deg: float = 4.0       # replay: max droop correction per joint while the plan holds a pose in FREE SPACE (0 = off); guarded (contact, load, 3 mm downward cap)
    grasp_trim: bool = False               # replay: the droop trim also runs in the pre-close hold at the grasp and is held through the close (long arm: the arm stood 5-9 mm short of table grasps)
    place_trim: bool = False               # replay: hold at the last place tick before the jaw opens until the trim has the arm on the planned place pose (long arm: every place stood 4-6 mm above its plan, the piece dropped); contact freezes it
    hold_load_margin_pct: float = 15.0     # the integral freezes when Present_Load exceeds the gravity-predicted load by this much (contact)
    hold_down_cap_mm: float = 3.0          # the correction never moves the TCP more than this far DOWN
    load_pct_per_nm: float = 40.0          # Present_Load % per N m of gravity torque (elbow: 0.36 N m = 14.4 %)
    grip_squeeze_deg: float = 1.0          # replay: once the jaw meets a piece, hold it this far past contact (gentle)
    grip_contact_max_deg: float = 0.0      # replay: a contact wider than the plan's hold + this is not the piece (a lagging jaw: long arm 2026-12-03); 0 = no bound
    grip_stall_ticks: int = 0              # replay: > 0 = contact is a sustained stall over this many ticks and holding = stalled > 2 deg short of the deepest close (long arm)
    temp_stop_c: float = 45.0              # long sessions (setup-board, games) stop between moves when any servo reads this hot (#439: the elbow is the endurance limit, PLA gate)
    confirm_real: bool = True              # real modes ask for a typed confirmation, and at the end whether to release torque
    segment_timeout_s: float = 90.0
    move_timeout_s: float = 600.0
    grip_stall_margin_rad: float = 0.025   # grasp check: holding if the jaw stops above min(planned squeeze + this, halfway to the closing command)
    time_scale: float = 1.0                # 1 = planner speed; --slow forces <= 0.25
    hover_height_m: float = 0.092          # TCP height above the board for --hover (clears a king)
    adopt_rest_deg: float = 8.0            # a resting arm this close to home_q_deg parks where it is for the run (no snap into the stops)
    wrist_look_height_m: float = 0.092     # TCP height of the hover the wrist camera looks at a piece from (relocate)
    table_group_m: float = 0.15            # table pieces within this of a wrist-looked piece take its correction (Session.place_from_table)
    table_look_clear_m: float = 0.025      # table picks: the wrist look hovers the TCP this far over the tallest piece within 45 mm (near the grasp pose)
    table_grip_margin_m: float = 0.005     # table picks: fixed pad stand-off before the slide (the planner's default 2.8 mm assumes a wrist-refined square)
    table_open_extra_m: float = 0.015      # table picks: jaw opening beyond the piece (default 9 mm): grasp tolerance (open - 2 margin) / 2 = 2.5 mm
    table_push_grasp: bool = False         # table picks: no fixed-pad slide; the moving jaw pushes the piece onto the fixed pad (tolerates errors up to the stand-off / the opening)
    preclose_look: bool = False            # table picks: at the bottom of the descent the wrist camera measures the piece and the grasp trim moves the jaws onto it (Session._preclose_look)
    preclose_max_mm: float = 15.0          # a pre-close correction larger than this is not trusted (the look saw something else)
    table_roll_window_deg: float = 0.0     # table picks: only jaw headings whose wrist roll stays within +-this of 0 (the wrist camera cable; 0 = any)
    ready_deg: list | None = None          # optional ready pose in calibrated degrees (6)
    home_q_deg: list | None = None         # parking pose (planner model degrees, 6) where every run starts and ends;
                                           # None = the planner's HOME_Q (folded over the base). Set it to the arm's own rest.
    # --- perception / refinement ---
    wrist_refine: bool = False             # needs the hand-eye calibration
    # --- recogniser (overhead camera piece reading): {} = local CPU ViT-S; {"remote": "http://127.0.0.1:8765"} = model server;
    #     keys: ckpt, arch, device ("cpu"|"cuda": cuda ONLY through dibs), threads, calib (path of a calib.json), remote
    recogniser: dict = field(default_factory=dict)          # {"kind": "piecepose"} = PiecePose instead (piecepose.py; keys weights, device, imgsz, half, frames, grab, warmup)
    board_reader: str = "yolo_colour"      # play.py's board reader: "yolo_colour" (occupancy + brightness, 2026-11-21) or "piecepose" (type, colour, pose: piecepose.py)
    use_recogniser: bool = True            # overhead piece recogniser (needs the overhead extrinsics + checkpoint); else image-diff + keyboard
    vision_remote: str | None = None       # "http://<laptop>:8765": YOLO and the recogniser run on piece_server.py there (a robot computer that
                                           # cannot run them, the Raspberry Pi on the rail carriage, #431); None = both run on this computer
    uncertain_thr: float = 0.85            # a square whose probability of the expected content is below this triggers a wrist look
    max_wrist_looks: int = 6
    # --- recording ---
    record_dir: str | None = None
    record_fps: float = 15.0

    def __post_init__(self):
        if self.arm != "stock" and tuple(self.workspace_z_m) == (0.002, 0.30):
            self.workspace_z_m = (0.002, 0.40)     # the long-arm planner transits at 0.303-0.343 m: a box top of 0.30 refused its own plans. The box is a rig setting (the stock rig sets its own in calib/ik_real.json)
        if self.max_roll_range_deg == 0.0 and self.arm.startswith("ext:") and sum(float(x) for x in self.arm[4:].split(",")) >= 250:
            self.max_roll_range_deg = 180.0      # the long arm (+140/+150): the roll the planner picks on the way to a pick can swing 230 deg (white e2e4, #407)
        if self.arm == "stock" and self.stall_guard_mm == 0.0 and self.pace_mm == 3.0 and self.cross_track_mm == 10.0:
            # real-arm safety defaults (decided on the 33 logged real runs, scripts/nov21_replay_check.py): the stall guard is ON (high-passed deviation > 40 mm, tighter near pieces); the absolute 3 mm pacing bound and 10 mm
            # cross-track abort are OFF: they trip on clean real runs (31-42 mm raw deviation from droop and lag). The per-joint tracking abort stays as the backstop.
            self.stall_guard_mm, self.pace_mm, self.cross_track_mm = 40.0, 0.0, 0.0
        if self.stall_margin is None:
            self.stall_margin = 0.0 if self.arm == "stock" else 0.70
        if self.drift_warn_mm < 0:
            self.drift_warn_mm = 12.0 if self.arm == "stock" else 0.0      # log-only (user decision 2026-11-23); decided apart from the stall-guard defaults: calib/ik_real.json sets the guards explicitly
        if self.arm == "stock" and self.max_speed_rad_s == 1.6:
            self.max_speed_rad_s = 0.8      # the long arm's 1.6 rad/s default asked the stock wrist for 92 deg/s: overload, torque OFF (2026-11-21). A stock arm never runs at it.

    @staticmethod
    def load(path: str | Path | None) -> "Config":
        p = Path(path) if path else ROOT / "calib" / "ik_real.json"
        if not p.exists():
            return Config()
        d = json.loads(p.read_text())
        known = Config.__dataclass_fields__
        bad = sorted(set(d) - set(known) - {"_comment"})
        if bad:
            raise ValueError(f"unknown config keys {bad} in {p}")
        for k in ("cam_size", "workspace_xy_m", "workspace_z_m"):
            if k in d:
                d[k] = tuple(d[k])
        return Config(**{k: v for k, v in d.items() if k in known})

    def save(self, path: str | Path) -> None:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_text(json.dumps(asdict(self), indent=1) + "\n")
