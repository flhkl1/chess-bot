#!/usr/bin/env bash
# Runs on the rig laptop, from play_white.sh (do not start it by hand without the board check). Needs ~/Desktop/chess/yuan-closed-loop,
# the arm checkout ~/Desktop/chess/chess-bot-long-arm and the board-state service. Moves the arm.
# Live game (2026-12-16, user "play white. go ahead"): the ARM plays White (Stockfish 1500), the person Black from across the board.
# usage: run_game.sh NAME "FEN" [extra play_loop options, e.g. --slow]
N=${1:?name}; FEN=${2:?fen}; shift 2
cd ~/Desktop/chess/yuan-closed-loop || exit 1
export CUDA_VISIBLE_DEVICES="" __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json
export CL_CFG=night_1208/run_logs/configs/ik_real_long.game.json CL_MAIN=play_loop.py
OUT=~/Desktop/chess/yuan-closed-loop/out/$N; mkdir -p ~/Desktop/chess/yuan-closed-loop/out
[ -e ~/Desktop/chess/run_logs/STOP_GAME ] && rm -f ~/Desktop/chess/run_logs/STOP_GAME
# 2026-12-10 (game1210r: "end the game" came during the countdown; the game's own start deleted that stop file and the arm left
# home): a stop file touched from here on ends the game at its first check, before anything moves (play_loop reads CL_LAUNCH_T)
export CL_LAUNCH_T=$(date +%s.%N)
echo; echo "GAME $N from: $FEN   options: $*"
echo "The arm plays White (Stockfish), you play Black on the board; the cameras read your moves."
echo "STOP: Space / Esc / q in this window (the arm HOLDS its pose), or the power switch (support the arm, it falls)."
for i in $(seq 15 -1 1); do printf "\rstarting in %2d s   (Ctrl-C now = cancel, nothing moves) " "$i"; sleep 1; done; echo
# 2026-12-10 sunrise (user: "the white balance might have to be readjusted. the sun's coming up"): the board cameras on auto
# exposure + auto white balance, set once the game has opened them and kept that way while it runs (something switches them
# back to manual at open; game1210g read every move on auto). CAM_AUTO=0 keeps whatever the game sets.
if [ "${CAM_AUTO:-1}" = 1 ]; then
  ( sleep 25; while pgrep -f "[p]lay_loop.py play" >/dev/null; do
      for d in /dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0 \
               /dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Apr_10_2024-10:29:26-N60V1-video-index0; do
        v4l2-ctl -d "$d" -c auto_exposure=3 -c white_balance_automatic=1 >/dev/null 2>&1; done; sleep 15; done ) &
fi
./cl.sh play --execute --i-am-at-the-robot --engine "$HOME/.local/bin/stockfish" --elo 1500 --think 1.0 --fen "$FEN" \
  --board-state ~/Desktop/chess/run_logs/board_state/state.json --jaw-ease-deg 2 --open-loop none --no-fallback --tcp-bias-mm=3.5,2.9,0 \
  --grasp-bias-mm=0,0,-8.5 --sag-mm 0 --seed-gain 0 --prior-corners 1 \
  --pose_weights ~/Desktop/chess/chess-bot-long-arm/weights/piecepose-v2-set42/pose_v2_set42.pt --look-frames 3 --grasp-retries 2 \
  --recenter-mm 4 --nadir-tall QKB --max-temp 70 --cool-to 60 --device cpu --out "$OUT" "$@" 2>&1 \
  | grep --line-buffered -v -E "amdgpu.ids|ik_chess_meshes" | tee "$OUT.log"
echo "GAME $N ENDED $(date +%H:%M:%S), exit ${PIPESTATUS[0]}; log $OUT.log"
