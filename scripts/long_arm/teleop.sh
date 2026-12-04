#!/usr/bin/env bash
# Long follower teleop on Jack's home rig, one word per stage (docs/LONG_ARM_HOME_BRINGUP.md):
#   scripts/long_arm/teleop.sh dry     # stage 1: leader only, the follower is never connected
#   scripts/long_arm/teleop.sh check   # stage 2: read-only start check (both arms hand-posed in the same pose)
#   scripts/long_arm/teleop.sh live [--trim JOINT=DEG ...]   # stage 3: live, person at the robot
# Leader id New (its 2026-11-09 calibration), follower so101_long_follower (LeLab 2026-12-03 17:55);
# shoulder_lift clipped to [-17, +75] deg because the spring bows and pops below about -20 deg.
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
  live)  exec python "$T" "${COMMON[@]}" --follower-port "$FOLLOWER" --i-am-at-the-robot "$@" ;;
  *) echo "usage: $0 dry|check|live [extra teleop_long args]"; exit 2 ;;
esac
