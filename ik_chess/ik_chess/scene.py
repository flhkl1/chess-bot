"""MuJoCo scene: SO-101 + parametrised board, 32 Staunton pieces + 2 spare queens, graveyard trays.
Built with MjSpec from the vendored so101.xml.

Contact tuning for grasping follows Kripner's vla-chess twin (Apache-2.0): elliptic cone, high impratio,
foam-like jaw friction. Everything else (board, pieces, trays) is ours."""
from __future__ import annotations

import os
import tempfile
from pathlib import Path

import chess
import mujoco
import numpy as np

from . import pieces as P
from .geometry import DEFAULT, PIECE_SETS, Layout, PIECE_NAMES, _rot2

ASSETS = Path(__file__).resolve().parent / "assets" / "so101"
ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
JOINT_RANGE = {"shoulder_pan": (-1.91986, 1.91986), "shoulder_lift": (-1.74533, 1.74533),
               "elbow_flex": (-1.69, 1.69), "wrist_flex": (-1.65806, 1.65806),
               "wrist_roll": (-2.74385, 2.84121)}   # the URDF's limits
TIMESTEP = 0.002
# MuJoCo's arena + stack. The automatic size overflowed with 398 contacts at jaw mu 0.15 (mj_stackAlloc, nefc 1878; #432, #369); 512 MiB (was 128 MiB, see below) is far above the largest peak measured with the stiff pads
# (54 MB arena, 501 contacts, dibs 7976/7978). Memory is only touched when used. Same constant and override as #368.
# 128 MiB was NOT enough for every state: mj_forward at q = 0 of the two-robot wrist-hardware scene (tests/test_wrist_hw.py::test_camera_pose_matches_lens_face, found on GitHub, re-land tip run 47616074851)
# has ncon 675 / nefc 4062, and mj_makeAR needs a dense nefc x nefc matrix (4062^2 x 8 B = 132 MB > 128 MiB: 'mj_stackAlloc: out of memory ... requested = 389952, available = 36888'). 512 MiB covers nefc up to ~8000 (3.9x that case).
ARENA_BYTES = 512 * 2**20
# Board, border lips and graveyard trays: the contact parameters a piece stands on. MuJoCo's default (solref 0.02 s, solimp 0.9/0.95) is so soft that the jaws' squeeze pressed a polyhaven pawn up to 3.9 mm into a FLAT board (#239).
# solref 0.004 is the stiffest a 0.002 s timestep allows (MuJoCo clamps the time constant to 2 x timestep); solimp 0.99 / 0.999 / 0.0005 m keeps the contact near rigid within 0.5 mm of penetration. One constant, so a warped board's
# surf_* tiles (board-surface) take the same numbers.
BOARD_CONTACT = dict(solref=[0.004, 1.0], solimp=[0.99, 0.999, 0.0005, 0.5, 2.0])
# Jaw (pad) contact parameters (#364, user decision 2026-12-01: "realistic stiff pads with the rubber-band friction 0.8, keeping today's grip heights").
# STIFF_PAD_CONTACT (the DEFAULT): the board's solimp on the jaw pads, solref unchanged. The pads are rubber bands on rigid jaws, so a pad cannot compress by more than the band is thick (about 1 mm, size-33 office band, pending the user's caliper);
# the old soft jaw sank 5-7 mm into a squeezed pawn and kicked it 2-5 mm when the jaws opened. With this contact at pad friction 0.8 the penetration is 0.3-0.4 mm and the kick under 0.45 mm (seed 5; max 0.75 mm over three seeds).
# It is only valid WITH a pad friction near 0.8: at 0.3 it loses pawns and pivots kings 8-12 deg in the grip (see JAW_MU_DEFAULT).
STIFF_PAD_CONTACT = dict(solref=[0.01, 1.0], solimp=list(BOARD_CONTACT["solimp"]))
# SOFT_JAW_CONTACT: the old jaw (solref 0.01 s, solimp left at MuJoCo's 0.9/0.95/0.001), kept for comparisons only: SimWorld(..., jaw_contact=SOFT_JAW_CONTACT). Nothing selects it by default.
SOFT_JAW_CONTACT = dict(solref=[0.01, 1.0], solimp=None)


def _envf(name, n):
    v = os.environ.get(name)
    return None if not v else [float(x) for x in v.split(",")][:n]


# IK_JAW_SOLREF="a,b" and IK_JAW_SOLIMP="d0,dw,width,mid,pow" are DIAGNOSTIC overrides of the default (the contact-model study); IK_GRIP_FORCERANGE (N.m) overrides the gripper actuator's squeeze ceiling. Unset = STIFF_PAD_CONTACT.
JAW_CONTACT = dict(solref=_envf("IK_JAW_SOLREF", 2) or list(STIFF_PAD_CONTACT["solref"]), solimp=_envf("IK_JAW_SOLIMP", 5) or list(STIFF_PAD_CONTACT["solimp"]))
ARM_RAISE = 0.0055        # default only: the scene uses Layout.arm_raise
CACHE = Path(tempfile.gettempdir()) / "ik_chess_meshes"
# spare queens (index 32,33): white, black
SPARE = {chess.WHITE: "spare_Q_white", chess.BLACK: "spare_Q_black"}


def _rot_z(a):
    c, s_ = np.cos(a), np.sin(a)
    return np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1.0]])


def _quat_z(yaw):
    h = yaw / 2
    return [float(np.cos(h)), 0, 0, float(np.sin(h))]


def piece_body_name(color, typ_letter, k):
    return f"{'w' if color else 'b'}_{typ_letter}_{k}"


ARMS_DIR = Path(__file__).resolve().parents[2] / "src" / "robot" / "arms"


ARM_PRESETS = {"short": "stock", "long": "ext:140,150", "long150": "ext:150,150", "long125": "ext:125,125"}    # short = stock SO-101 (the stable default); long / long_fallback30 = +125/+125 / +112.5 mm (arm-57mm, make_arm.py)
MAKE_ARM_PRESETS = ("long_fallback30",)
REMOVED_EXTENDED_MSG = "the 50 mm extended arm was removed on 2026-12-03; use 'long'"


def arm_name(arm) -> str:
    """Canonical arm id: 'stock' | 'long' | ... | 'ext:dU,dF' (millimetres of upper-arm / forearm extension)."""
    if isinstance(arm, (tuple, list)):
        return f"ext:{float(arm[0]):g},{float(arm[1]):g}"
    if isinstance(arm, str) and arm.startswith("extended"):
        raise ValueError(REMOVED_EXTENDED_MSG)
    return ARM_PRESETS.get(arm, arm)


LIFT_PLAN_UPPER_LONG = 1.3090   # rad (+75 deg, #300): the folded corner of the long arm (gripper vs the shoulder bracket's spring-pin hardware) first touches at lift 90 / elbow +95 (head washer), 27 mm clear at lift 75; normal use stays under 60. A SOFT limit: it cannot stop a power-off fall
LIFT_PLAN_LIMIT_LONG = -0.9599   # rad (-55 deg): the POWERED long arm never plans/runs shoulder_lift below this (the steel spring-pin anchor stack touches the upper-arm plates at lift <= -60 deg with the elbow folded; PR #151). The model range stays at the post (-57) so the rest poses exist; it does not apply to the stock arm
LIFT_LIMIT_LONG = -0.995      # rad (-57 deg): the long arm's shoulder spring post limits the lift range below this (arm agent, VERIFICATION.md)
# #454 row 1 (DEC3, the real long arm; USER DECISION 2026-12-04 00:17: "make sure the simulator uses our current spring setup/problem"): the planner's shoulder-lift floor is a property of the SPRING fitted.
# The DEFAULT is the CURRENT hardware: the 70 mm spring ('spring70') buckles and pops below servo -20 deg, so its operating floor is servo -17 = planner -7 deg (docs/DEC3.md on jack/long-arm-bringup,
# spring analysis #441). A fixed spring mount ('post') keeps -55 deg (LIFT_PLAN_LIMIT_LONG). Select with IK_SPRING (a key of SPRING_LIFT_FLOOR_DEG) or set the floor directly with IK_LIFT_FLOOR_DEG
# (degrees, planner frame). Read at call time (apply_joint_limits), never cached. When the structural redesign (cord link, pin 10 mm back, on-centre spring option) exists, its entry becomes the default.
SPRING_LIFT_FLOOR_DEG = {"post": -55.0, "spring70": -7.0, "none": -50.0}   # none: 2026-12-06 00:30 Andrew REMOVED the spring; the shoulder
                                                                         # leans back onto the mount at planner -54.45 deg (servo -78.2)
DEFAULT_SPRING = "spring70"      # the fitted spring (back on since 12-07, #439; USER 2026-12-04 00:17 "make sure the simulator uses our current spring setup"): its tendon is in the model
DEFAULT_LIFT_FLOOR_DEG = SPRING_LIFT_FLOOR_DEG["none"]   # USER 2026-12-10 (b8 refused: the near rank needs lift -13..-35 deg): "Please remove any hard limits in the code that would have
                                 # prevented such planning." With IK_SPRING unset the floor is the shoulder mount (-50; mount -54.45), NOT the spring's -7 deg buckling floor; IK_SPRING=spring70
                                 # applies that floor. IK_SPRING=none also drops the tendon: the twin of the Dec 10 games (the real-arm launchers set it, scripts/long_arm/real_arm_defaults.sh, PR #610)


def lift_plan_limit_long():
    """The long arm's powered shoulder-lift floor (rad, planner frame): IK_LIFT_FLOOR_DEG if set, else the floor of IK_SPRING when it is set ('spring70': -7 deg; 'post' = LIFT_PLAN_LIMIT_LONG, -55 deg;
    'none': -50 deg), else DEFAULT_LIFT_FLOOR_DEG (no hard floor: the shoulder mount, USER 2026-12-10)."""
    v = os.environ.get("IK_LIFT_FLOOR_DEG")
    if v:
        return float(np.radians(float(v)))
    name = os.environ.get("IK_SPRING")
    if not name:
        return float(np.radians(DEFAULT_LIFT_FLOOR_DEG))
    if name not in SPRING_LIFT_FLOOR_DEG:
        raise ValueError(f"IK_SPRING={name!r}: unknown spring, choose one of {sorted(SPRING_LIFT_FLOOR_DEG)} or set IK_LIFT_FLOOR_DEG")
    return LIFT_PLAN_LIMIT_LONG if name == "post" else float(np.radians(SPRING_LIFT_FLOOR_DEG[name]))


def apply_joint_limits(arm):
    """Set the module-wide joint limits for this arm (long arms: shoulder_lift >= -57 deg). Must run before building a world."""
    from . import arm as _arm
    _arm.LO[:], _arm.HI[:] = _arm.PRISTINE_LO, _arm.PRISTINE_HI          # idempotent: start from the import-time range, not from what an earlier build (a Twin narrows both in place) left behind (#335)
    a = arm_name(arm)
    lo = -1.74533
    if a.startswith("ext:"):
        dU, dF = (float(x) for x in a[4:].split(","))
        if dU + dF >= 250:
            lo = LIFT_LIMIT_LONG
    JOINT_RANGE["shoulder_lift"] = (lo, 1.74533)
    if not _arm.HOME_FIXED:
        _arm.HOME_Q[:] = _arm.rest_q(lo == LIFT_LIMIT_LONG)          # every arm rests facing forward, folded on its stops (user rule 2026-11-23)
    _arm.LO[1] = max(lo, lift_plan_limit_long()) if lo == LIFT_LIMIT_LONG else lo          # powered motion on a long arm: no lower than -55 deg (the model range keeps the post for the rest poses)
    _arm.HI[1] = min(1.74533, LIFT_PLAN_UPPER_LONG) if lo == LIFT_LIMIT_LONG else 1.74533          # powered motion on a long arm: no higher than +75 deg (#300); the model range keeps the full physical range          # powered motion on a long arm: no lower than -55 deg (the model range keeps the post for the rest poses)


def _slim_tips(xml: Path, out: Path) -> Path:
    """Slim, tapered fingertips (hardware/so101_long_print/FINGERTIPS.md section 6): the stock collision pieces within 62 mm of the jaw tip are replaced
    by three convex slabs per jaw (same pads, TCP, holes). Written next to the generated arm; the meshes are copied into <out>_slim/assets."""
    import re
    import shutil
    import sys
    sd = out.parent / (out.name + "_slim")
    dst = sd / (Path(xml).stem + "_slim.xml")
    if dst.exists():
        return dst
    tools = Path(__file__).resolve().parents[2] / "hardware" / "so101_long_print" / "tools"
    sys.path.insert(0, str(tools))
    import patch_sim_gripper as PG
    src = sd / "src"
    src.mkdir(parents=True, exist_ok=True)
    (src / "arm.xml").write_text(re.sub(r'meshdir="[^"]*"', f'meshdir="{sd / "assets"}"', Path(xml).read_text(), count=1))      # the patch tool copies the slim meshes next to the originals there
    if not (src / "assets").exists():
        (src / "assets").symlink_to(ARMS_DIR / "assets")
    d, _model = PG.patch(src / "arm.xml", sd)
    t = Path(d).read_text()
    t = re.sub(r'meshdir="[^"]*"', f'meshdir="{sd / "assets"}"', t, count=1)
    dst.write_text(t)
    return dst


def _pla_masses(xml, out) -> Path:
    """PLA link masses (issue #136): the printed long follower is PLA on the X1C, so the sim's shoulder / upper_arm / lower_arm masses come from the ONE source of truth
    hardware/so101_long_print/masses_pla.json (slicer estimates until the printed parts are weighed; `measured_g` entries there win), via src/robot/arms/pla_masses.py.
    ON by default for the parametric long arms ("ext:dU,dF"); IK_PLA_MASSES=0 restores the generator's masses. IK_SLIM_TIPS=1 also uses the slim jaws' masses (the slim fingertips are UNUSED, #137)."""
    if os.environ.get("IK_PLA_MASSES", "1") == "0":
        return Path(xml)
    import sys
    sys.path.insert(0, str(ARMS_DIR))
    import pla_masses
    xml = Path(xml)
    dst = xml.with_name(xml.stem + ("_pla_slim" if os.environ.get("IK_SLIM_TIPS") == "1" else "_pla") + ".xml")
    m = pla_masses.load_masses(slim_jaws=os.environ.get("IK_SLIM_TIPS") == "1")
    src_t = xml.stat().st_mtime
    if not dst.exists() or dst.stat().st_mtime < max(src_t, pla_masses.MASSES.stat().st_mtime):
        pla_masses.patch_xml(xml, dst, m)
    return dst


def arm_xml(arm) -> Path:
    """MJCF of the arm: preset "short"/"stock" (vendored), "long" (+140/+150, make_arm.py), another variant name
    ("so6dof"), a path to an .xml, or (dU, dF) / "ext:dU,dF" = a parametric extension generated by
    src/robot/arms/make_arm.py (--upper-ext dU --fore-ext dF, millimetres) into the mesh cache."""
    a = arm_name(arm)
    if a in MAKE_ARM_PRESETS:
        import sys
        mk = ARMS_DIR / "make_arm.py"
        if not mk.exists():
            raise FileNotFoundError(f"{mk} not found: merge main / branch arm-57mm (make_arm.py) to use the '{a}' arm")
        sys.path.insert(0, str(ARMS_DIR))
        import make_arm
        xml, _urdf = make_arm.build(*make_arm.PRESETS[a])
        return Path(xml)
    if a.startswith("ext:"):
        dU, dF = (float(x) for x in a[4:].split(","))
        mk = ARMS_DIR / "make_arm.py"
        import hashlib
        key = hashlib.sha1(b"".join((ARMS_DIR / f).read_bytes() for f in ("make_arm.py", "build_variants.py", "so101_stock.xml", "so101_stock.urdf") if (ARMS_DIR / f).exists())).hexdigest()[:8]
        out = CACHE / f"arm_ext_{dU:g}_{dF:g}_{key}"          # keyed by the generator's inputs: another checkout or an edited generator never reuses a stale model
        xml = out / "so101_custom.xml"
        if not xml.exists():                      # the generator's own naming (make_arm.build: so101_u<dU>_f<dF>.xml)
            cands = sorted(c for c in out.glob("*.xml") if "_pla" not in c.name and "_slim" not in c.name) if out.is_dir() else []
            if cands:
                xml = cands[0]
        if not xml.exists():
            if not mk.exists():
                raise FileNotFoundError(f"{mk} not found: pull main (arm agent's make_arm.py) to use parametric arms")
            import shutil, subprocess, sys
            # generate into a private directory and publish it with one atomic rename: concurrent processes (parallel render workers, parallel tests)
            # never read a half-written model; the loser of a race discards its copy
            tmp = out.with_name(f"{out.name}.tmp{os.getpid()}")
            shutil.rmtree(tmp, ignore_errors=True)
            subprocess.run([sys.executable, str(mk), "--upper-ext", f"{dU:g}", "--fore-ext", f"{dF:g}", "--out", str(tmp)], check=True)
            if not list(tmp.glob("*.xml")):
                raise FileNotFoundError(f"make_arm.py produced no .xml in {tmp}")
            try:
                os.rename(tmp, out)
            except OSError:                       # `out` exists: another process published first, or a stale directory holds no base model
                if not [c for c in out.glob("*.xml") if "_pla" not in c.name and "_slim" not in c.name]:
                    # stale: e.g. a /tmp cleaner removed the base .xml / .urdf and kept the recently read *_pla.xml (2026-12-11, PR #610: every build failed
                    # with IndexError until /tmp was cleared). Complete it with this build; _pla_masses rewrites the variant, older than the new base model
                    shutil.copytree(tmp, out, dirs_exist_ok=True)
                shutil.rmtree(tmp, ignore_errors=True)
            xml = sorted(c for c in out.glob("*.xml") if "_pla" not in c.name and "_slim" not in c.name)[0]
        if os.environ.get("IK_SLIM_TIPS") == "1":
            xml = _slim_tips(xml, out)
        return _pla_masses(xml, out)
    if Path(a).suffix == ".xml" and Path(a).exists():
        return Path(a)
    return ASSETS / "so101.xml" if a == "stock" else ARMS_DIR / f"so101_{a}.xml"


STYLES = {   # board colours (rgba); `slab` is the frame
    "walnut": dict(light=[0.90, 0.80, 0.62, 1], dark=[0.42, 0.27, 0.16, 1], slab=[0.36, 0.24, 0.15, 1]),
    "green": dict(light=[0.93, 0.93, 0.80, 1], dark=[0.33, 0.50, 0.33, 1], slab=[0.20, 0.30, 0.20, 1]),
    "blue": dict(light=[0.85, 0.88, 0.92, 1], dark=[0.35, 0.45, 0.62, 1], slab=[0.22, 0.28, 0.40, 1]),
    "grey": dict(light=[0.80, 0.80, 0.78, 1], dark=[0.40, 0.40, 0.42, 1], slab=[0.15, 0.15, 0.16, 1]),
}


def _camera(W, name, eye, look, fovy):
    eye, look = np.array(eye, float), np.array(look, float)
    z = eye - look
    z /= np.linalg.norm(z)
    x = np.cross([0, 0, 1], z)
    if np.linalg.norm(x) < 1e-6:
        x = np.array([1.0, 0, 0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.stack([x, y, z], 1).flatten())
    W.add_camera(name=name, pos=list(eye), quat=list(q), fovy=fovy)


def jaw_mu():
    """THE jaw (pad) friction coefficient: the scene's jaw geoms AND every friction-dependent limit of the time law (timelaw.HeldPiece) read it from here.
    Set it with IK_JAW_MU (the measured pad value goes into this one setting). Read at call time, never cached."""
    return float(os.environ.get("IK_JAW_MU", JAW_MU_DEFAULT))


def grip_n():
    """THE squeeze force per pad (N) the time law's slip limits assume (IK_GRIP_N). In the sim the pad force is set by the gripper actuator (forcerange 1 N.m, hold command 0.05 rad
    inside the contact); `scripts/grip_probe.py` measures the real contact normal force per pad. On the real arm it is set by the gripper servo's current limit (test T12)."""
    return float(os.environ.get("IK_GRIP_N", GRIP_N_DEFAULT))


GRIP_N_DEFAULT = "6.0"        # ASSUMED until scripts/grip_probe.py has measured the sim (then set to the measured, conservative value)
JAW_MU_DEFAULT = "0.8"        # the real pads are rubber bands (about 0.8); the user's decision 2026-12-01 (#364), paired with STIFF_PAD_CONTACT. Was 0.3 (bare printed pad, FINGERTIPS.md, assumed), and 2.2 before that.
#                               Do not set 0.3 with the stiff pads: they lose pawns and pivot kings 8-12 deg in the grip (the old soft jaw held pawns at 0.3 only by sinking 4 mm per side around them).


# The spring's rate, initial tension and pull-start length are the user's MEASURED values (spring_law.py, spring_measured.json, 2026-12-02)
SPRING_BEHIND, SPRING_ABOVE, SPRING_B, SPRING_C = 0.110, 0.040, 0.058, 0.025


def _add_spring(spec):
    """Shoulder gravity spring of the long arm as a spatial tendon: base post on the pan-rotating `shoulder` body 110 mm behind and
    40 mm above the lift axis, eye on `upper_arm` 58 mm along the link and 25 mm off its back edge (src/robot/analysis/spring_validate.py)."""
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    S = d.xpos[m.body("upper_arm").id].copy()
    Aw = S + np.array([-SPRING_BEHIND, 0.0, SPRING_ABOVE])
    Bw = S + np.array([-SPRING_C, 0.0, SPRING_B])

    def loc(body, P):
        bid = m.body(body).id
        return d.xmat[bid].reshape(3, 3).T @ (P - d.xpos[bid])

    sh = next(b for b in spec.bodies if b.name == "shoulder")
    ua = next(b for b in spec.bodies if b.name == "upper_arm")
    sh.add_site(name="spring_base", pos=list(loc("shoulder", Aw)), size=[0.003, 0, 0], group=3)
    ua.add_site(name="spring_arm", pos=list(loc("upper_arm", Bw)), size=[0.003, 0, 0], group=3)
    from . import spring_law, springviz   # springviz: rendering only, hides MuJoCo's tendon tube (a floating arc when slack), adds the print kit's post and ear
    for t in spring_law.add_tendons(spec):       # 3 tendons: the rate + the initial-tension step (see spring_law)
        t.group = springviz.HIDE_GROUP
    springviz.add_print_features(spec, m, d)


def _tweak_arm(child, arm="short", mu=None, layout=None, jaw_contact=None):
    spec = child
    a_ = arm_name(arm)
    if a_.startswith("ext:") and sum(float(x) for x in a_[4:].split(",")) >= 250 and os.environ.get("IK_SPRING", DEFAULT_SPRING) != "none":
        _add_spring(spec)        # the spring tendon only while one is fitted (IK_SPRING != none)
    for body in ("moving_jaw_so101_v1", "gripper"):
        b = next(bb for bb in spec.bodies if bb.name == body)
        for gm in b.geoms:
            if gm.contype or gm.conaffinity:       # foam-like jaws (high friction, soft, condim 6, priority 1)
                gm.friction = [jaw_mu() if mu is None else float(mu), 0.08, 0.002]
                gm.condim = 6
                gm.priority = 1
                jc = JAW_CONTACT if jaw_contact is None else jaw_contact        # per-world dict(solref=[..], solimp=[..5] | None); None = the module default
                gm.solref = jc["solref"]
                if jc["solimp"] is not None:
                    gm.solimp = jc["solimp"]
    next(a for a in spec.actuators if a.name == "gripper").forcerange = [-float(os.environ.get("IK_GRIP_FORCERANGE", "1.0")), float(os.environ.get("IK_GRIP_FORCERANGE", "1.0"))]
    js = float(getattr(layout, "jaw_shift", 0.0) or 0.0)
    if js:          # the jaws and the TCP up the gripper axis (local +z; the approach is -z) by Layout.jaw_shift, before the wrist camera's solids are added
        g_ = next(b for b in spec.bodies if b.name == "gripper")
        for gm in g_.geoms:
            gm.pos = [float(gm.pos[0]), float(gm.pos[1]), float(gm.pos[2]) + js]
        for st in g_.sites:
            st.pos = [float(st.pos[0]), float(st.pos[1]), float(st.pos[2]) + js]
        mjb = next(b for b in spec.bodies if b.name == "moving_jaw_so101_v1")
        mjb.pos = [float(mjb.pos[0]), float(mjb.pos[1]), float(mjb.pos[2]) + js]
    for name in ARM_JOINTS:
        j = next(j for j in spec.joints if j.name == name)
        lo, hi = JOINT_RANGE[name]
        j.range = [lo, hi]
        a = next(a for a in spec.actuators if a.name == name)
        a.ctrlrange = [lo, hi]
        _ff = float(os.environ.get("IK_FORCE_FRAC", "1.0"))
        a.forcerange = [-2.94 * _ff, 2.94 * _ff]
        if os.environ.get("IK_SERVO") == "ff" and name != "gripper":      # #111: realistic soft position loop; the trajectory's inverse-dynamics torque is fed forward in arm.Servo.tick
            _kp, _kv = float(os.environ.get("IK_SERVO_KP", "20.0")), float(os.environ.get("IK_SERVO_KV", "1.5"))
            a.gainprm[0] = _kp
            a.biasprm[1] = -_kp
            a.biasprm[2] = -_kv          # real STS3215 12 V stall torque (the vendored model allowed 3.35); IK_FORCE_FRAC=0.8 makes 80 % of stall the hard ceiling of the executed motion
    from . import wristcam
    if wristcam.wrist_hw.enabled():          # IK_WRIST_HW=1: official hex-nut mount + camera module (visual + collision + mass) on every gripper
        wristcam.wrist_hw.add(spec)
    grip = next(b for b in spec.bodies if b.name == "gripper")
    wc = grip.add_camera(name="wrist")
    wc.pos = list(wristcam.mount_pose()[:3, 3])
    Rm = wristcam.mount_pose()[:3, :3] * np.array([1, -1, -1])
    qq = np.zeros(4)
    mujoco.mju_mat2Quat(qq, Rm.flatten())
    wc.quat = list(qq)
    wc.fovy = float(np.rad2deg(2 * np.arctan(np.tan(np.deg2rad(wristcam.W.CAM_HFOV) / 2) * 360 / 640)))
    # solids that stick out of the gripper (the real wrist camera's housing and bracket), names r<k>_wristmount_<i>: no
    # contacts in the twin's PHYSICS (the box pushed the queen held in the jaws out of place, so every queen move failed
    # verify_target) and no mass; motion.Clearance checks them like gripper geoms (pieces, board, the arm itself)
    official = wristcam.wrist_hw.enabled()       # IK_WRIST_HW=1 swaps Jack's housing for the official hex-nut mount (comparison runs): never both
    for i, g in enumerate(() if official else (getattr(layout, "wrist_geoms", ()) or ())):
        _ph = int(os.environ.get("IK_HOUSING_PHYSICS") == "1")      # demo/diagnosis only: the camera box takes part in contacts (it pushes pieces); default 0 = planner-checked solid with no contacts
        kw = dict(name=f"wristmount_{i}", contype=_ph, conaffinity=_ph, density=0, rgba=[0.95, 0.95, 0.92, 1], group=1)
        if g[0] == "box":
            grip.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=list(g[1]), quat=list(g[2]), size=list(g[3]), **kw)
        elif g[0] == "capsule":
            grip.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=list(g[1]), size=[g[2], 0, 0], **kw)
    # the REAL camera as physics solids (thin plate + lens barrel, inside the envelope above): they take part in contacts, so a camera hit is visible in the truth world even when the planner's belief
    # was wrong. Added to the gripper body, so MuJoCo's parent/child filter skips the wrist and the moving jaw; names r<k>_wristcam_<i>.
    # IK_WRIST_CONTACTS=0 leaves them out: the twin of the Dec 10 games (PR #610), which had no camera solids. The real-arm launchers set it (scripts/long_arm/real_arm_defaults.sh): with a
    # rig's own housing pose the solids stick out of the envelope (lens 7.3 mm, plate 5.5 mm on the 42 mm rig), and the planner's clearance model sees them (motion.Clearance: every gripper
    # geom with contacts), so the rig's grasp choices changed
    for i, g in enumerate(() if official or os.environ.get("IK_WRIST_CONTACTS") == "0" else (getattr(layout, "wrist_contacts", ()) or ())):
        kw = dict(name=f"wristcam_{i}", contype=1, conaffinity=1, density=0, rgba=[0.12, 0.12, 0.12, 1] if g[0] == "cylinder" else [0.97, 0.97, 0.95, 1], group=1)
        if g[0] == "box":
            grip.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=list(g[1]), quat=list(g[2]), size=list(g[3]), **kw)
        elif g[0] == "cylinder":
            grip.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=list(g[1]), quat=list(g[2]), size=[g[3][0], g[3][1], 0], **kw)
    wm = () if official else (getattr(layout, "wrist_mass", ()) or ())
    if wm:           # the housing solids above carry no mass and the gripper has an explicit <inertial>: the camera + bracket + housing is a geom-less child body (as wrist_hw does for the official mount)
        c = grip.add_body(name="wristmount_mass", pos=[float(v) for v in wm[1]])
        c.mass, c.inertia = float(wm[0]), [1e-5, 1e-5, 1e-5]
        c.explicitinertial = 1
        c.ipos = [0.0, 0.0, 0.0]            # the COM is AT the body origin (the camera centre): MjSpec leaves ipos equal to pos otherwise, which put the camera mass at twice its offset (found by the torque-moment test)


def build(layout: Layout = DEFAULT, cam_w=640, cam_h=360, with_pieces=True, arm="short", style="walnut", jaw_mu_=None, jaw_contact_=None):
    """-> (MjModel, meta). One arm per entry of layout.robots (names prefixed r0_, r1_). meta['piece_start'] maps body
    name -> start square | None; meta['robots'][k] has the joint/actuator/body ids of robot k."""
    apply_joint_limits(arm)
    spec = mujoco.MjSpec()
    spec.option.timestep = TIMESTEP
    _mem = os.environ.get("IK_MJ_MEMORY", "")
    spec.memory = (-1 if _mem == "auto" else int(float(_mem))) if _mem else ARENA_BYTES      # MuJoCo arena + stack; IK_MJ_MEMORY overrides ("auto" = MuJoCo's own estimate; diagnostic). Does not change the physics (test_world_arena)
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = float(os.environ.get("IK_IMPRATIO", "10.0"))       # contact-model knobs for the creep study (#111): defaults unchanged
    spec.option.noslip_iterations = int(os.environ.get("IK_NOSLIP", "5"))      # DEFAULT 5 (was 0): with 0 a held piece creeps 0.8-2.9 mm in 7 s (a solver artifact); with 5 it moves < 0.01 mm. IK_NOSLIP=0 opts out (cb-soue)
    if layout.scene_tilt:                        # gravity along the ARM's own -z (the board is the tilted thing in the real frame)
        spec.option.gravity = [float(v) for v in np.asarray(layout.scene_tilt, float).reshape(3, 3) @ np.array([0.0, 0.0, -9.81])]
    W = spec.worldbody
    L = layout
    for k, (rx, ry, ryaw) in enumerate(L.robots):
        child = mujoco.MjSpec.from_file(str(arm_xml(arm)))
        _tweak_arm(child, arm, jaw_mu_, L, jaw_contact_)
        cb = next(b for b in child.bodies if b.name == "base")
        q_base = _quat_z(np.pi / 2 + np.deg2rad(ryaw))
        if L.scene_tilt:                         # the arm stands tilted by R relative to the (flat) board: base orientation R . Rz
            Rb = np.asarray(L.scene_tilt, float).reshape(3, 3) @ _rot_z(np.pi / 2 + np.deg2rad(ryaw))
            q_base = np.zeros(4)
            mujoco.mju_mat2Quat(q_base, Rb.flatten())
            q_base = [float(v) for v in q_base]
        if L.rail_axis and k == 0:               # carriage on a slide joint (simul rail, #220): the arm base is a child of the carriage body, a stiff position actuator holds / moves it
            ax, ay, lo, hi = L.rail_axis
            car = W.add_body(name=f"r{k}_carriage", pos=[rx, ry, L.arm_raise])
            car.mass, car.inertia, car.explicitinertial = 3.0, [0.02, 0.02, 0.02], 1
            car.ipos = [0.0, 0.0, 0.0]           # COM at the carriage origin (MjSpec otherwise leaves ipos equal to pos: the 3 kg sat at twice its world offset)
            car.add_joint(name=f"r{k}_rail", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[ax, ay, 0.0], range=[lo, hi], damping=20.0)
            if L.rail_roll_k > 0:                # the V-wheel carriage rolls about the rail axis on its wheels' compliance: a torsion spring (the bench test's K) with light damping (#227)
                car.add_joint(name=f"r{k}_roll", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[ax, ay, 0.0], stiffness=float(L.rail_roll_k), damping=30.0, range=[-0.2, 0.2], limited=True)
            kb = float(L.rail_belt_k)            # the servo + belt: a position actuator through the belt's spring, force-limited at the servo's peak
            spec.add_actuator(name=f"r{k}_rail_act", target=f"r{k}_rail", trntype=mujoco.mjtTrn.mjTRN_JOINT, gaintype=mujoco.mjtGain.mjGAIN_FIXED, gainprm=[kb] + [0.0] * 9,
                              biastype=mujoco.mjtBias.mjBIAS_AFFINE, biasprm=[0.0, -kb, -2.0 * float(np.sqrt(kb * 8.0))] + [0.0] * 7, ctrllimited=0,
                              forcelimited=1, forcerange=[-float(L.rail_force_max), float(L.rail_force_max)])
            fr = car.add_frame(pos=[0, 0, 0], quat=q_base)
        else:
            fr = W.add_frame(pos=[rx, ry, L.arm_raise], quat=q_base)
        fr.attach_body(cb, f"r{k}_", "")
    spec.add_material(name="m_floor", rgba=[0.55, 0.52, 0.47, 1])
    fn = L.table_normal() if L.table_top is not None else np.array([0.0, 0.0, 1.0])
    ax = np.cross([0.0, 0.0, 1.0], fn)
    ang = float(np.arctan2(np.linalg.norm(ax), fn[2]))
    fq = [1.0, 0.0, 0.0, 0.0] if ang < 1e-9 else [float(np.cos(ang / 2)), *[float(v) for v in ax / np.linalg.norm(ax) * np.sin(ang / 2)]]
    W.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[2, 2, 0.1], material="m_floor", quat=fq,
               pos=[0, 0, float(L.table_z_at((0.0, 0.0)) if L.table_top is not None else 0.0)])   # the table the off-board pieces stand on (Layout.table_top, level in the real frame with table_level; 0 = the sim's floor)
    # ---- board -----------------------------------------------------------------------------
    st = STYLES[style]
    half = 4 * L.square + L.border
    spec.add_material(name="m_slab", rgba=st["slab"])
    spec.add_material(name="m_light", rgba=st["light"])
    spec.add_material(name="m_dark", rgba=st["dark"])
    bb = W.add_body(name="board", pos=[L.center[0], L.center[1], 0], quat=_quat_z(np.deg2rad(L.yaw_deg)))
    S = L.surface
    hmin = 0.0
    if S is not None and not S.is_flat:
        assert L.border_lip == 0, "a measured surface board has a flush border"
        # Tiles, not an hfield: a convex piece mesh resting on an hfield tipped (measured: 3-5 deg at a 0.5 deg slope), while boxes are exact.
        # Each tile is a box whose top face is tangent to the surface at its centre; neighbouring tiles overlap by 2 %, the step between two
        # tangent planes is second order (< 0.05 mm at 2 mm tile pitch... see tests/test_surface_scene.py for the measured seat error).
        nsub = 4                                          # tiles per square side
        lim = 4 * L.square
        pitch = 2 * lim / (8 * nsub)
        gr = (np.arange(8 * nsub) + 0.5) * pitch - lim
        th = 0.006
        hs = []
        for iu, uu in enumerate(gr):
            for iv, vv in enumerate(gr):
                lc = np.array([uu, vv])
                wc = np.asarray(S.center) + _rot2(L.yaw_deg) @ lc
                z = float(S.height(wc))
                nl = _rot2(-L.yaw_deg) @ np.asarray(S.normal(wc))[:2]
                nn = np.array([nl[0], nl[1], np.sqrt(max(1 - nl @ nl, 0.0))])
                ax = np.cross([0, 0, 1.0], nn)
                q = [1.0, 0.0, 0.0, 0.0]
                if np.linalg.norm(ax) > 1e-12:
                    ang = np.arcsin(np.linalg.norm(ax)); ax = ax / np.linalg.norm(ax)
                    q = [float(np.cos(ang / 2)), *[float(v) for v in ax * np.sin(ang / 2)]]
                ctr = np.array([uu, vv, z]) - nn * th
                hs.append(z)
                bb.add_geom(name=f"surf_{iu}_{iv}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[pitch * 0.51, pitch * 0.51, th], pos=ctr, quat=q,
                            material="m_slab", priority=1, friction=[0.6, 0.005, 0.0001], **BOARD_CONTACT)      # the slab's contact parameters (#239 / #253): the tiles are the playing surface on a warped board
        hmin = float(min(hs)) - L.board_thick
    top_slab = L.board_thick + min(hmin, 0.0) - (0.0005 if hmin else 0.0) - (0.006 if hmin else 0.0)
    bb.add_geom(name="board_slab", type=mujoco.mjtGeom.mjGEOM_BOX, size=[half, half, top_slab / 2],
                pos=[0, 0, top_slab / 2], material="m_slab", priority=1, friction=[0.6, 0.005, 0.0001], **BOARD_CONTACT)
    if L.border_lip > 0 and L.border > 0:        # raised border: four strips around the playing area (collide with jaws/arm)
        lip, bd, hp = L.border_lip, L.border, 4 * L.square
        for nm, sz, ps in (("l", [bd / 2, half, lip / 2], [-(hp + bd / 2), 0, L.board_thick + lip / 2]),
                           ("r", [bd / 2, half, lip / 2], [hp + bd / 2, 0, L.board_thick + lip / 2]),
                           ("n", [hp, bd / 2, lip / 2], [0, -(hp + bd / 2), L.board_thick + lip / 2]),
                           ("f", [hp, bd / 2, lip / 2], [0, hp + bd / 2, L.board_thick + lip / 2])):
            bb.add_geom(name=f"lip_{nm}", type=mujoco.mjtGeom.mjGEOM_BOX, size=sz, pos=ps, material="m_slab", priority=1,
                        friction=[0.6, 0.005, 0.0001], **BOARD_CONTACT)
    for col in range(8):
        for row in range(8):
            f, r = 7 - col, 7 - row
            light = (f + r) % 2 == 1
            sqn = f"{'abcdefgh'[f]}{r+1}"
            kw = {}
            zc = L.board_thick
            if S is not None and not S.is_flat:          # the painted square follows the surface (centre height, local normal)
                zc = float(S.height(L.square_xy(sqn)))
                nl = _rot2(-L.yaw_deg) @ np.asarray(S.normal(L.square_xy(sqn)))[:2]
                nn = np.array([nl[0], nl[1], np.sqrt(max(1 - nl @ nl, 0.0))])
                ax = np.cross([0, 0, 1.0], nn)
                if np.linalg.norm(ax) > 1e-9:
                    ang = np.arcsin(np.linalg.norm(ax)); ax = ax / np.linalg.norm(ax)
                    kw["quat"] = [float(np.cos(ang / 2)), *[float(v) for v in ax * np.sin(ang / 2)]]
            bb.add_geom(name=f"sq_{sqn}", type=mujoco.mjtGeom.mjGEOM_BOX,
                        size=[L.square / 2, L.square / 2, 0.0003],
                        pos=[(col - 3.5) * L.square, (row - 3.5) * L.square, zc + 0.0003],
                        material="m_light" if light else "m_dark", contype=0, conaffinity=0, **kw)
    # ---- graveyard trays -----------------------------------------------------------------------
    spec.add_material(name="m_tray", rgba=[0.25, 0.30, 0.34, 1])
    spec.add_material(name="m_slot", rgba=[0.33, 0.39, 0.43, 1])
    for i, (cx, cy, hx, hy) in enumerate(L.tray_rects() if L.table_top is None else ()):      # with a table_top the slots are marks on the table: no platform
        W.add_geom(name=f"tray{i}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, L.board_thick / 2],
                   pos=[cx, cy, L.board_thick / 2], material="m_tray", priority=1, friction=[0.6, 0.005, 0.0001], **BOARD_CONTACT)
    for k in range(len(L.robots)):
        for idx, p in enumerate(L.tray_slots(k)):
            W.add_geom(name=f"slot{k}_{idx}", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.4 * L.tray_pitch, 0.0003, 0],
                       pos=[p[0], p[1], p[2] + 0.0003], material="m_slot", contype=0, conaffinity=0)
    # ---- extra fixed obstacles (Layout.extra_statics) ------------------------------------------
    for i, (shape, cx_, cy_, z0_, hx_, hy_, hz_) in enumerate(L.extra_statics):
        if shape == "cyl":
            W.add_geom(name=f"xs{i}", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[hx_, hz_ / 2, 0], pos=[cx_, cy_, z0_ + hz_ / 2], material="m_tray", priority=1, friction=[0.6, 0.005, 0.0001])
        else:
            W.add_geom(name=f"xs{i}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx_, hy_, hz_ / 2], pos=[cx_, cy_, z0_ + hz_ / 2], material="m_tray", priority=1, friction=[0.6, 0.005, 0.0001])
    # ---- pieces ---------------------------------------------------------------------------------
    start = {}
    if with_pieces:
        pset = L.piece_set
        PR = PIECE_SETS[pset]
        meshes = P.write_meshes(CACHE, L.piece_scale, pset)
        for typ, m in meshes.items():
            for i, f in enumerate(m["parts"]):
                spec.add_mesh(name=f"{typ}_c{i}", file=str(f))
            spec.add_mesh(name=f"{typ}_vis", file=str(m["visual"]))
        spec.add_material(name="m_white", rgba=[0.93, 0.92, 0.88, 1])
        spec.add_material(name="m_black", rgba=[0.12, 0.11, 0.11, 1])

        def vol(pts):
            return sum(np.pi * (p1[0] - p0[0]) / 3 * (p0[1] ** 2 + p0[1] * p1[1] + p1[1] ** 2)
                       for p0, p1 in zip(pts[:-1], pts[1:]))

        def add_piece(name, typ, color, pos):
            m = meshes[typ]
            b = W.add_body(name=name, pos=[pos[0], pos[1], pos[2] + 0.0003])
            b.add_freejoint()
            dens = m["mass"] / vol(m["pts"])
            for i in range(len(m["parts"])):
                b.add_geom(name=f"{name}_c{i}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"{typ}_c{i}",
                           density=dens, rgba=[1, 1, 1, 0], group=3, friction=[0.6, 0.005, 0.0001],
                           solref=[0.004, 1.0])
            b.add_geom(name=f"{name}_vis", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"{typ}_vis",
                       material="m_white" if color else "m_black", contype=0, conaffinity=0, density=0)

        counts = {}
        for sq, pc in chess.Board().piece_map().items():
            L_ = PIECE_NAMES[pc.symbol().upper()]
            let = pc.symbol().upper()
            k = counts.get((pc.color, let), 0)
            counts[(pc.color, let)] = k + 1
            name = piece_body_name(pc.color, let, k)
            sqn = chess.square_name(sq)
            add_piece(name, L_, pc.color, L.square_xyz(sqn))
            start[name] = sqn
        for color in (chess.WHITE, chess.BLACK):
            name = piece_body_name(color, "Q", 1)       # the spare queen, slot 0 of its robot's tray
            rk, si = L.spare_slot(color)
            add_piece(name, "queen", color, L.tray_slot(rk, si))
            start[name] = None
    # ---- cameras / light ------------------------------------------------------------------------
    c0 = np.array([L.center[0], L.center[1], 0.0])
    # robot-side obliquely-looking "overhead" camera (66 deg elevation, as on the real rig) and the diagonal camera,
    # both placed relative to the board centre
    from .cams import diag_pose, overhead_pose
    ov = overhead_pose(L, arm)
    _camera(W, "overhead", ov[0], ov[1], ov[2])
    _camera(W, "diag", *diag_pose(L)[:2], diag_pose(L)[2])
    _camera(W, "top", c0 + [0.0, 0.0, 0.62], c0 + [0.0, 0.0001, 0.0], 48)
    _camera(W, "view", c0 + [0.0, -0.45, 0.34], c0 + [0.0, 0.0, 0.02], 55)
    _camera(W, "view2", c0 + [0.46, -0.13, 0.26], c0 + [0.02, -0.04, 0.02], 45)
    k_ = 4 * L.square - 0.16                      # grow the view with the board
    _camera(W, "threeq", c0 + [-0.55 - 1.2 * k_, -0.26 - 0.4 * k_, 0.40 + 1.0 * k_], c0 + [0.0, 0.0, 0.05], 50)   # 3/4 view from the side, both arms in view
    W.add_light(name="sun", pos=[0.3, 0.0, 1.2], dir=[-0.2, 0.15, -1], diffuse=[0.62, 0.62, 0.62],
                specular=[0.10, 0.10, 0.10], castshadow=False)
    W.add_light(name="fill", pos=[-0.4, 0.1, 0.8], dir=[0.4, 0.1, -0.8], diffuse=[0.28, 0.28, 0.28],
                castshadow=False)
    from . import envscene
    if envscene.enabled():
        envscene.apply(spec, L)
    pc = os.environ.get("IK_PIECE_COLOURS")      # test hook: "r,g,b;r,g,b" (white set; black set) overrides the piece colours, e.g. for the wrist-locator robustness runs
    if pc and with_pieces:
        for nm, c in zip(("m_white", "m_black"), pc.split(";")):
            next(m_ for m_ in spec.materials if m_.name == nm).rgba = [float(x) for x in c.split(",")] + [1.0]
    spec.visual.global_.offwidth = max(cam_w, 1280)
    spec.visual.global_.offheight = max(cam_h, 720)
    model = spec.compile()
    robots = []
    for k in range(len(L.robots)):
        pf = f"r{k}_"
        names = ARM_JOINTS + ["gripper"]
        robots.append(dict(prefix=pf, qadr=[model.joint(pf + n).qposadr[0] for n in names],
                           vadr=[model.joint(pf + n).dofadr[0] for n in names],
                           act=[model.actuator(pf + n).id for n in names],
                           gbody=model.body(pf + "gripper").id, jbody=model.body(pf + "moving_jaw_so101_v1").id,
                           site=model.site(pf + "gripperframe").id, base=model.body(pf + "base").id,
                           shoulder=model.body(pf + "shoulder").id, cam=pf + "wrist",
                           rail=(dict(qadr=model.joint(pf + "rail").qposadr[0], vadr=model.joint(pf + "rail").dofadr[0], act=model.actuator(pf + "rail_act").id, axis=(float(L.rail_axis[0]), float(L.rail_axis[1])),
                                      lo=float(L.rail_axis[2]), hi=float(L.rail_axis[3]),
                                      roll_qadr=(model.joint(pf + "roll").qposadr[0] if L.rail_roll_k > 0 else None), roll_k=float(L.rail_roll_k)) if (L.rail_axis and k == 0) else None)))
    meta = dict(layout=L, piece_start=start, robots=robots, arm=arm, jaw_mu=(jaw_mu() if jaw_mu_ is None else float(jaw_mu_)), jaw_contact=(JAW_CONTACT if jaw_contact_ is None else jaw_contact_))      # THIS world's pad friction (jaw geoms + time law): a per-world value, the env default only when none is given
    return model, meta
