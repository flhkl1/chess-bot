"""The settings the Dec 10 games planned with (PR #610): scripts/long_arm/real_arm_defaults.sh pins them for both real-arm launchers, and
real/tests/test_real_arm_defaults.py checks the launcher against DEC10_ENV. Tests from the rig branch that check the rig's own twin run under
dec10_env(), because main's newer simulator defaults (the servo-lag model #478 above all) never ran on the arm (#615; user 2026-12-14, "fix everything")."""
import contextlib
import os

DEC10_ENV = {"IK_REAL_SERVO": "0", "IK_RELEASE_RATE": "1.5", "IK_HOLD_GAP_TYPES": "knight", "IK_UNLOAD_BEFORE_RELEASE": "0", "IK_SPRING": "none", "IK_WRIST_CONTACTS": "0"}

# three of the settings are read once, when ik_chess.motion is imported: dec10_env() sets them there too
_MOTION = {"HOLD_GAP_TYPES": tuple(t for t in DEC10_ENV["IK_HOLD_GAP_TYPES"].split(",") if t),
           "RELEASE_RATE": float(DEC10_ENV["IK_RELEASE_RATE"]),
           "UNLOAD_BEFORE_RELEASE": DEC10_ENV["IK_UNLOAD_BEFORE_RELEASE"] == "1"}


@contextlib.contextmanager
def dec10_env():
    """Plan and execute with the Dec 10 settings for the duration, then restore the environment and ik_chess.motion exactly."""
    from ik_chess import motion as M
    old_env = {k: os.environ.get(k) for k in DEC10_ENV}
    old_m = {n: getattr(M, n) for n in _MOTION}
    os.environ.update(DEC10_ENV)
    for n, v in _MOTION.items():
        setattr(M, n, v)
    try:
        yield
    finally:
        for n, v in old_m.items():
            setattr(M, n, v)
        for k, v in old_env.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
