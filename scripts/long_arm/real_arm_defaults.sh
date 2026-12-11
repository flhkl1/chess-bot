# Sourced by the real-arm launchers (scripts/long_arm/ik.sh, src/closed_loop/rig/cl.sh).
# Keeps the real arm moving as it did in every real-arm run so far, including the Dec 10 games (PR #610). Main's newer
# defaults for these settings were made and tested in the simulator and have not run on the arm; they stay the defaults
# for the simulator and CI. Each one can be overridden for a run, e.g. IK_REAL_SERVO=1 cl.sh ... tries main's value.
export IK_REAL_SERVO="${IK_REAL_SERVO:-0}"                        # #478: the twin's servo lag model and #568's predicted-clearance check (main: on)
export IK_RELEASE_RATE="${IK_RELEASE_RATE:-1.5}"                  # #261/#550: jaw-opening speed at the release, rad/s (main: 0.3)
export IK_HOLD_GAP_TYPES="${IK_HOLD_GAP_TYPES:-knight}"           # pieces whose hold pose is read from the jaw gap (main: knight,pawn)
export IK_UNLOAD_BEFORE_RELEASE="${IK_UNLOAD_BEFORE_RELEASE:-0}"  # #261: back the put-down off before the jaw opens (main: on)
export IK_SPRING="${IK_SPRING:-none}"                            # no spring tendon in the twin, -50 deg floor: what the Dec 10 games planned with (main: the spring70 tendon, same floor)
export IK_WRIST_CONTACTS="${IK_WRIST_CONTACTS:-0}"                # #305: no camera plate / lens solids in the twin, as on Dec 10 (main: on; with the rig's housing pose they stick out of the envelope 5-7 mm)
