#!/bin/bash
# the pawn tour with unbuffered output and without lerobot's clamp warnings: tour_run.sh LOG [extra tour args]
cd ~/Desktop/chess/chess-bot-long-arm || exit 1
LOG=$1; shift
export PYTHONUNBUFFERED=1
scripts/long_arm/ik.sh tour --execute "$@" 2>&1 | grep --line-buffered -v -E 'WARNING:root|goal_pos|^\{|^ +.[a-z_]+.: \{' | tee "$LOG"
echo "EXIT ${PIPESTATUS[0]}" >> "$LOG"
sleep 3600
