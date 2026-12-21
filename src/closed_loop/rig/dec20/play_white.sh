#!/usr/bin/env bash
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
RIG=~/.cache/claude-scratch/main/rig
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

SIDE_DEV=/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Apr_10_2024-10:29:26-N60V1-video-index0
echo "== 2. board check"
age=$(( $(date +%s) - $(stat -c %Y "$PASSF" 2>/dev/null || echo 0) ))
if [ -f "$PASSF" ] && [ "$PASSF" -nt "$MODEL" ] && [ "$age" -lt $(( CHECK_MAX_MIN * 60 )) ]; then
  echo "   skipped: passed $(( age / 60 )) min ago ($(cat "$PASSF")); the board model has not changed since"
else
  # 2026-12-20 23:28 (game1220c's first start): the 2000-min skip window had run out, so the check ran, opened the unplugged side
  # camera and stopped ("cannot open camera"; nothing moved). Without the side camera the check now looks from a copy of its
  # config without it, as the game does below.
  CHK_CFG=
  if [ ! -e "$SIDE_DEV" ]; then
    CHK_CFG=$RIG/ik_real_long.calib.noside.json
    "$PY" -c 'import json,sys; c=json.load(open(sys.argv[1])); c["cam_diagonal"]=None; json.dump(c, open(sys.argv[2],"w"), indent=1)' "${CL_CFG:-$ARM/calib/ik_real_long.json}" "$CHK_CFG" \
      || { echo "STOPPED: could not write $CHK_CFG"; exit 1; }
    echo "   the side camera is missing: the check looks without it ($CHK_CFG)"
  fi
  CL_CFG="${CHK_CFG:-${CL_CFG:-}}" "$RIG/board_selfcal.sh" "$FEN" || { echo "STOPPED: the board check failed and the self-calibration could not fix it (see above)"; exit 1; }
fi

# 2026-12-20 (the side camera, the NexiGo, fell off the USB bus on 12-19 and again on 12-20; the game then stopped at its start,
# "cannot open camera"): without it the game runs on the overhead camera alone, from a copy of the config without the side camera
# (run_service.sh then confirms moves at margin 1.0, as on 2026-12-10 when only the overhead read the board)
if [ ! -e "$SIDE_DEV" ]; then
  CFG0=${CL_CFG:-$RIG/ik_real_long.game.g32.topp3.homeR.json}
  CL_CFG=${CFG0%.json}.noside.json
  "$PY" -c 'import json,sys; c=json.load(open(sys.argv[1])); c["cam_diagonal"]=None; json.dump(c, open(sys.argv[2],"w"), indent=1)' "$CFG0" "$CL_CFG" \
    || { echo "STOPPED: could not write $CL_CFG"; exit 1; }
  export CL_CFG
  echo "== SIDE CAMERA MISSING (the NexiGo is not on the USB bus): this game reads the board with the overhead camera alone"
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
# board-state service watchdog (2026-12-17; game1216s: the service died at 22:00:21 and the person's move went unseen): a service
# that is gone or silent for 2 min during the game is restarted from the position it last wrote (svc_watchdog.sh; tests/)
"$RIG/svc_watchdog.sh" $$ "$FEN" &

echo "== 5. game"
# CL_BLIND_OK=1 (user 2026-12-10: "Drop the safety constraints ... Use the closed loo planner"): a look that finds no board pose
# (a corner square: game1216a's O-O stopped on every try over h1 without it) goes on with the loop's own estimate from the board model
# 2026-12-16 (user at the rig: "Idk why the bot is giving up so often", "Its undersstimating grasp distance", "Needs to reach
# farther"): the neighbor check no longer refuses a pick or place (it takes the orientation with the most room; CL_NB_STRICT=1
# refuses as before), and pieces read on rank 6 and beyond are aimed CL_REACH_MM (default 5) farther from the arm's base
# 2026-12-16 (user: "When the robot fails to grasp a piece, it should re-evaluate the global board positioning first"): a missed
# grasp goes home, the board cameras read the whole board, and a misread move of the person's is corrected before the arm
# tries again (CL_RECHECK=0: off)
# 2026-12-16 (user: "Put it at 90fps"): the wrist camera runs at CAM_FPS_WRIST frames a second (ik_chess/real/cameras.py open_rig)
# 2026-12-16 (user: "The king g3 failed, actually, like dropped out of its hand. Grab lower"): the king is grasped at its waist, 30 mm up
# (PIECES; a --pieces option given to this script wins)
# 2026-12-16 (user: "Just go directly to the square you're going to make the move from ... You don't need to go to the center of the
# board and hover over there"): CL_DIRECT_HOVER=1: from the rest straight to the first square (one checked joint-space line, 15 mm from
# every piece), by the ready pose only where no such route exists
# 2026-12-16 (user: "the 2 overhead cameras should already be watching ... even if the robot is trying to go home, should say, okay,
# stop, I saw a move"): CL_WATCH_EARLY=1: the person's reply is watched from the moment the arm's move is confirmed; the way home stops
# when the reply is seen and the next move starts from there. And (game1216n: the king fell back onto h2, the game waited 20 min):
# the arm's move read as NOT on the board CL_NOTMADE_S (10) s after the arm got home: the arm makes it again (CL_NOTMADE_TRIES, 2)
# 2026-12-16 (game1216m: the user said "I'm ready" while the board still held the old game; the arm went for a knight on g1 that
# was not there): before the first move the game checks the board cameras' read against the FEN (play_loop start_verdict: more
# than 1 piece read where the position has none or the other color's, or more than 3 of its pieces unseen). On a mismatch it
# prints which squares differ and waits, then starts by itself once the board matches; no usable read for 60 s: it starts
# without the check. CL_START_CHECK=0: off
# 2026-12-18 (user 04:36: "make sure that the arm and the wrist properly places pieces in the box or off to the side of the board
# without placing it on top of other pieces, and make sure that they have it on separate places"): CL_TRAY_SLOTS = the table slots
# fitted to the real box (rig/tray_slots_B.json: 2-4 down the middle of the box, then 5.. on the table between the box and the arm),
# the box walls are obstacles of the planner's twin; the slots in use are kept on disk across launches and games (closed_loop/
# tray_ledger.py, run_logs/tray_ledger.json), so a drop never lands on an earlier piece. The person empties the box: CL_TRAY_RESET=1
# at the next launch. CL_TRAY_SLOTS=off: the old grid; CL_TRAY_LEDGER=off: the old counter
# 2026-12-20: defaults = the new room (the capture box beside the a-file: tray_slots_B_1219.json; knight close -6: pieces_kinglow_knight6.json)
# USER 2026-12-20: "I really dont care about captures. Just drop them from a relatively high height anywhere in the box": CL_BOX_DROP=1
# (play_loop table_slot, run_real hop): the taken piece is let go at the carry height over the box's slots in turn; no ledger, the box
# never fills. CL_BOX_DROP=0: set down on a free slot as before
CL_BOX_DROP=${CL_BOX_DROP:-1} CL_TRAY_SLOTS=${CL_TRAY_SLOTS:-$RIG/tray_slots_B_1219.json} \
CAM_FPS_WRIST=${CAM_FPS_WRIST:-90} CL_RETIME=${CL_RETIME:-local} CL_MIKE=1 CL_NO_FLOOR=1 CL_BLIND_OK=1 CL_SVC_MARGIN=1.0 CL_REACH_MM=${CL_REACH_MM:-5} \
  CL_DIRECT_HOVER=${CL_DIRECT_HOVER:-1} CL_WATCH_EARLY=${CL_WATCH_EARLY:-1} \
  "$RIG/run_game_white.sh" "$NAME" "$FEN" --pieces "${PIECES:-$RIG/pieces_kinglow_knight6.json}" "$@"
