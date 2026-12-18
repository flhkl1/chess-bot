#!/usr/bin/env bash
# Runs on the rig laptop in tmux robot:ROBOT, with a person at the board and the power switch. Needs the rest of this folder,
# the arm checkout ~/Desktop/chess/chess-bot-long-arm, tmux windows VIDEOS/SERVICE (and MIKE with MIKE=1, run_mike.sh is not in the repo). Moves the arm.
# ONE command for a rig game, the arm playing White, that runs with nobody watching the logs (user 2026-12-16: "everything will
# run without you (Claude) monitoring. So eg all these checks etc will have to be part of the program"). Run it in tmux
# robot:ROBOT with a person at the board:   play_white.sh [NAME] [FEN] [play_loop options]
#   (options go to the game, e.g. --robot-moves e1g1 --resume-hops 1: finish O-O whose king hop an earlier run made)
#   1. servo preflight (rig_preflight.py): rewrites the speed/acceleration registers a test driver can leave behind; stops on a
#      servo protection bit or heat
#   2. board check (board_selfcal.sh: the game's own wrist looks + the piece check; on a FAIL the wrist registers the board itself,
#      the pieces confirm it, it is written and checked again). Skipped when a check passed in the last CHECK_MAX_MIN minutes
#      (default 120) and the board model has not changed since. Stops only if the self-calibration cannot fix it
#   3. helpers: the video offloader (started if it is not running) and a fresh board-state service for this FEN (window SERVICE)
#   4. Mike only with MIKE=1 (user 2026-12-16 09:58: "Turn off Mike"); then he starts with the game and stops when it ends. Without
#      him the game is silent (CL_MIKE=1 keeps spd-say off either way)
#   5. the game (run_game_white.sh: Stockfish 1500 plays White through the arm; the game retries every failed move itself)
set -u
RIG="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARM=~/Desktop/chess/chess-bot-long-arm
PY=~/Desktop/chess/chess-bot-ik-real/.venv/bin/python
NAME="${1:-game$(date +%m%d_%H%M)}"
FEN="${2:-rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1}"
if [ $# -ge 2 ]; then shift 2; else shift $#; fi
PASSF=~/Desktop/chess/run_logs/calib/LAST_CHECK_PASS
MODEL=$ARM/calib/board_model_long.json
CHECK_MAX_MIN=${CHECK_MAX_MIN:-120}
echo "== $(date +%T) PLAY $NAME (the arm is White): $FEN ${*:+ options: $*}"
[ -e "$ARM/ESTOP" ] && { echo "STOPPED: the e-stop file $ARM/ESTOP is there (remove it to play)"; exit 1; }

free_gb=$(df --output=avail -BG / | tail -1 | tr -dc 0-9)
[ "$free_gb" -lt 2 ] && { echo "STOPPED: only ${free_gb} GB free on disk (the game's videos need room; the offloader frees it as it uploads)"; exit 1; }
echo "== 1. servo preflight (disk: ${free_gb} GB free)"
"$PY" "$RIG/rig_preflight.py" || { echo "STOPPED: servo preflight failed (see above)"; exit 1; }

echo "== 2. board check"
age=$(( $(date +%s) - $(stat -c %Y "$PASSF" 2>/dev/null || echo 0) ))
if [ -f "$PASSF" ] && [ "$PASSF" -nt "$MODEL" ] && [ "$age" -lt $(( CHECK_MAX_MIN * 60 )) ]; then
  echo "   skipped: passed $(( age / 60 )) min ago ($(cat "$PASSF")); the board model has not changed since"
else
  "$RIG/board_selfcal.sh" "$FEN" || { echo "STOPPED: the board check failed and the self-calibration could not fix it (see above)"; exit 1; }
fi

echo "== 3. helpers"
if ! pgrep -f "video_offload.py --repo" >/dev/null; then
  tmux kill-window -t robot:VIDEOS 2>/dev/null; tmux new-window -d -t robot -n VIDEOS
  tmux send-keys -t robot:VIDEOS "cd $ARM && python3 -u scripts/long_arm/video_offload.py --repo andrewboldi/chess-bot-videos 2>&1 | tee -a ~/Desktop/chess/run_logs/video_offload.log" Enter
  echo "   video offloader started (window VIDEOS)"
else echo "   video offloader running"; fi
pkill -f board_state_service.py 2>/dev/null; sleep 1
tmux kill-window -t robot:SERVICE 2>/dev/null; tmux new-window -d -t robot -n SERVICE
tmux send-keys -t robot:SERVICE "$RIG/run_service.sh '$FEN'" Enter
echo "   board-state service started for this FEN (window SERVICE)"

echo "== 4. Mike"
if [ "${MIKE:-0}" = 1 ]; then
  tmux kill-window -t robot:MIKE 2>/dev/null; tmux new-window -d -t robot -n MIKE
  tmux send-keys -t robot:MIKE "$RIG/run_mike.sh" Enter
  echo "   Mike started (window MIKE); he stops when the game ends"
else echo "   off (MIKE=1 to have him talk); the game itself stays silent"; fi

stop_helpers() {
  [ "${MIKE:-0}" = 1 ] && tmux send-keys -t robot:MIKE q Enter 2>/dev/null
  pkill -INT -f board_state_service.py 2>/dev/null
  echo "== $(date +%T) Mike and the board-state service stopped; the video offloader keeps uploading"
}
trap stop_helpers EXIT

# disk guard (2026-12-16: 2.3 GB free when game1216c started; a game records about 70 MB a minute): below DISK_MIN_MB free
# (default 1024) the game is ended at its next check, between moves (the stop file never interrupts a hop); the offloader
# frees room as it uploads
( while kill -0 $$ 2>/dev/null; do
    mb=$(df --output=avail -BM / | tail -1 | tr -dc 0-9)
    if [ "$mb" -lt "${DISK_MIN_MB:-1024}" ] && pgrep -f "[p]lay_loop.py play" >/dev/null; then
      echo "== $(date +%T) DISK: only ${mb} MB free: the game ends at its next check (between moves)"
      touch ~/Desktop/chess/run_logs/STOP_GAME; break
    fi
    sleep 30
  done ) &

echo "== 5. game"
# CL_BLIND_OK=1 (user 2026-12-10: "Drop the safety constraints ... Use the closed loo planner"): a look that finds no board pose
# (a corner square: game1216a's O-O stopped on every try over h1 without it) goes on with the loop's own estimate from the board model
CL_MIKE=1 CL_NO_FLOOR=1 CL_BLIND_OK=1 CL_SVC_MARGIN=1.0 "$RIG/run_game_white.sh" "$NAME" "$FEN" "$@"
