#!/usr/bin/env bash
# Board-state service (Jack 12-08): overhead + side camera, fused; reads the live frames the game writes. FEN = the game's start.
cd ~/Desktop/chess/run_logs/board_state || exit 1
# 2026-12-19 new room: the side camera reads colors badly across the window light, so it only fills in (board_state.weights_default)
export CL_SIDE_WEIGHT=${CL_SIDE_WEIGHT:-0.3}
# 2026-12-20: the side camera off the USB bus: only the overhead reads the board, so a move is confirmed at margin 1.0 (as on 2026-12-10)
[ -e /dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Apr_10_2024-10:29:26-N60V1-video-index0 ] || export BS_MARGIN=${BS_MARGIN:-1.0}
export CUDA_VISIBLE_DEVICES="" PYTHONPATH=~/Desktop/chess/chess-bot-long-arm/.yolo_pkgs PYTHONUNBUFFERED=1
exec ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python board_state_service.py --fen "$1" 2>&1 | tee -a ~/Desktop/chess/run_logs/board_state/service_1209.log
