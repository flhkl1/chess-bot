#!/usr/bin/env bash
# Runs on the rig laptop, in tmux robot:SERVICE, started by play_white.sh. Needs ~/Desktop/chess/run_logs/board_state/board_state_service.py
# and the rig venv. Reads the cameras, moves nothing.
# Board-state service (Jack 12-08): overhead + side camera, fused; reads the live frames the game writes. FEN = the game's start.
cd ~/Desktop/chess/run_logs/board_state || exit 1
export CUDA_VISIBLE_DEVICES="" PYTHONPATH=~/Desktop/chess/chess-bot-long-arm/.yolo_pkgs PYTHONUNBUFFERED=1
exec ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python board_state_service.py --fen "$1" 2>&1 | tee -a ~/Desktop/chess/run_logs/board_state/service_1209.log
