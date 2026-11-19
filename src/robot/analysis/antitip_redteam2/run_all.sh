#!/bin/sh
# order: rest pose wrench -> extra wrench sets -> frame (loads, hand calcs, sweep) -> platform.  Needs /tmp/claude-1000/structural/*.npz from the anti-tip branch and the exported anti-tip tree (see rt2_common.py).
PY=~/berkeley/cs180/final_project/chess-bot/.venv/bin/python; GEO=~/.cache/claude-scratch/hw/geo/bin/python; cd "$(dirname "$0")"
$PY rt2_restpose.py && $PY rt2_w10.py && $GEO rt2_frame_loads.py && python3 rt2_frame_hand.py && $GEO rt2_frame_sweep.py && $PY rt2_platform_run.py
