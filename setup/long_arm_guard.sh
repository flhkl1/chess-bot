# Shell guard for the LONG SO-101 follower (sourced by setup/env.sh; works in bash and zsh).
#
# LeRobot's own lerobot-teleoperate / lerobot-record centre every joint on the middle of its calibrated range. The long follower's spring post cuts its
# shoulder_lift range, so the stock chain drives that joint ~21 deg off (in simulation: picks missed by ~110 mm, pieces knocked over). For the long follower use
# src/robot/arms/leader_stock/teleop_long.py / record_long.py (docs/LEADER_STOCK.md). The long follower's LeRobot id is so101_long_follower; any robot id
# containing "long" is treated as long. Any other follower id passes straight through to LeRobot.
#
# This is a convenience guard for interactive shells that sourced env.sh. It is not a security boundary (`command lerobot-teleoperate ...` bypasses it, and
# non-interactive shells do not source env.sh); the rules in AGENTS.md and the checks in the wrappers back it up.

# _chess_long_arg NAME ARGS...   print the value of --NAME=VALUE or --NAME VALUE (first match), nothing if absent
_chess_long_arg() {
  _cla_name="$1"; shift
  _cla_prev=""
  for _cla_a in "$@"; do
    case "$_cla_a" in
      "$_cla_name"=*) printf '%s' "${_cla_a#*=}"; return 0 ;;
    esac
    if [ "$_cla_prev" = "$_cla_name" ]; then printf '%s' "$_cla_a"; return 0; fi
    _cla_prev="$_cla_a"
  done
  return 0
}

# _chess_long_check TOOL ARGS...   returns 0 (and prints a refusal) when the arguments name the long follower
_chess_long_check() {
  _clc_tool="$1"; shift
  _clc_id="$(_chess_long_arg --robot.id "$@")"
  case "$_clc_id" in
    *[Ll][Oo][Nn][Gg]*) ;;
    *) return 1 ;;
  esac
  _clc_rp="$(_chess_long_arg --robot.port "$@")"; _clc_rp="${_clc_rp:-<follower port>}"
  _clc_tp="$(_chess_long_arg --teleop.port "$@")"; _clc_tp="${_clc_tp:-<leader port>}"
  _clc_ti="$(_chess_long_arg --teleop.id "$@")"; _clc_ti="${_clc_ti:-leader}"
  {
    echo "REFUSED: $_clc_tool must not be used with the LONG follower (--robot.id=$_clc_id)."
    echo "  LeRobot centres each joint on its calibrated range; the long arm's spring post cuts shoulder_lift, so the stock chain drives it ~21 deg off."
    echo "  Use the long-arm wrapper, in three stages (details: docs/LEADER_STOCK.md, 'Teleop and calibration steps'):"
    if [ "$_clc_tool" = "lerobot-record" ]; then
      _clc_repo="$(_chess_long_arg --dataset.repo_id "$@")"; _clc_repo="${_clc_repo:-local/my_dataset}"
      _clc_script="record_long.py"
      _clc_extra=" --dataset-repo-id $_clc_repo --task \"<instruction>\" --num-episodes 1 --overhead <cam> --wrist <cam>"
    else
      _clc_script="teleop_long.py"; _clc_extra=""
    fi
    _clc_base="python src/robot/arms/leader_stock/$_clc_script --leader-port $_clc_tp --leader-id $_clc_ti --follower-port $_clc_rp --follower-id $_clc_id$_clc_extra"
    echo "    1. $_clc_base --dry-run                         (leader only, nothing can move)"
    echo "    2. $_clc_base --check-only --i-am-at-the-robot  (read-only start check at READY)"
    echo "    3. $_clc_base --i-am-at-the-robot               (live, a person at the robot)"
  } >&2
  return 0
}

lerobot-teleoperate() {
  if _chess_long_check lerobot-teleoperate "$@"; then return 2; fi
  command lerobot-teleoperate "$@"
}

lerobot-record() {
  if _chess_long_check lerobot-record "$@"; then return 2; fi
  command lerobot-record "$@"
}
