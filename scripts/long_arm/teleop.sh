#!/usr/bin/env bash
# Long follower teleop on Jack's home rig, one word per stage (docs/LONG_ARM_HOME_BRINGUP.md):
#   scripts/long_arm/teleop.sh dry     # stage 1: leader only, the follower is never connected
#   scripts/long_arm/teleop.sh check   # stage 2: read-only start check (both arms hand-posed in the same pose)
#   scripts/long_arm/teleop.sh live [--trim JOINT=DEG ...]   # stage 3: live, person at the robot
#   scripts/long_arm/teleop.sh touch   # live + recorded: corner touches (episode 0) and square-centre touches (episode 1)
# Leader id New (its 2026-11-09 calibration), follower so101_long_follower (LeLab 2026-12-03 17:55);
# shoulder_lift clipped to [-17, +75] deg because the spring bows and pops below about -20 deg.
# Ready pose = the long arm's folded rest (shoulder on the spring post, -63 deg, below that floor): live and touch first raise the follower slowly
# (--ramp-start-s, RAMP_S=6 s) to the leader's clipped pose, then teleop starts. Hold the leader still in its folded ready pose until "slow start done".
set -euo pipefail
cd "$(dirname "$0")/../.."
set +u; source setup/env.sh >/dev/null; set -u
LEADER=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B90151704-if00
FOLLOWER=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91027328-if00
T=src/robot/arms/leader_stock/teleop_long.py
COMMON=(--leader-port "$LEADER" --leader-id New --lift-limits -17 75)
stage="${1:-}"; shift || true
case "$stage" in
  dry)   exec python "$T" "${COMMON[@]}" --dry-run --seconds "${SECONDS_DRY:-20}" "$@" ;;
  check) exec python "$T" "${COMMON[@]}" --follower-port "$FOLLOWER" --check-only --i-am-at-the-robot "$@" ;;
  live)  exec python "$T" "${COMMON[@]}" --follower-port "$FOLLOWER" --ramp-start-s "${RAMP_S:-6}" --i-am-at-the-robot "$@" ;;
  touch) # recorded, live, joint states only (no camera: the touches need none, and the capture page may hold the cameras): episode 0 = the 4 playing-area corners a1 h1 h8 a8 (hold 3 s each, still ONLY there); episode 1 = square centres e4 d5 b2 g2 b7 g7
         exec python src/robot/arms/leader_stock/record_long.py "${COMMON[@]}" --follower-port "$FOLLOWER" --dataset-repo-id "local/long_touch_$(date +%Y%m%d_%H%M)" \
              --task "episode 1: corners a1 h1 h8 a8 / episode 2: centres e4 d5 b2 g2 b7 g7; gripper closed, hold each touch still 3 s" --num-episodes 2 --episode-time-s "${TOUCH_S:-120}" --reset-time-s 15 --ramp-start-s "${RAMP_S:-6}" --i-am-at-the-robot "$@" ;;
  *) echo "usage: $0 dry|check|live|touch [extra teleop_long args]"; exit 2 ;;
esac
