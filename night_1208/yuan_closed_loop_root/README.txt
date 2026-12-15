yuan-closed-loop: Yuan's wrist closed loop on this PC (made 2026-12-05 through the panel's terminal). Delete the folder to undo it.

  cl.sh        launcher: src/closed_loop/run_real.py with the runner's own interpreter (chess-bot-ik-real/.venv), the
               exports and the one-real-arm-run lock of scripts/long_arm/ik.sh, plus .yolo_pkgs (ultralytics). The runner,
               calib and weights are those of ~/Desktop/chess/chess-bot-long-arm; nothing in that checkout is changed.
  src/         a copy of the checkout's src/closed_loop and src/board (9a6c6e1f) with ONE changed file: run_real.py
               (check --squares [--heights-mm]: FK against vision at a hover over each of several squares; check.json)
  wrist_snap.py  one wrist frame, cameras only
  src/closed_loop/traced_play_loop.py + trace_spans.py (2026-12-08): play_loop.py with per-stage spans. CL_MAIN=traced_play_loop.py
               instead of play_loop.py, same arguments; spans to ~/Desktop/chess/run_logs/trace/*.jsonl, shown by the panel's
               Observe tab (Pipeline). Nothing else changes: it wraps functions by name (a missing one is listed, never fatal).
  out/         what the runs here wrote (frames, loop_log.json, check.json)

No hardware (run 2026-12-05, all passed):
  ./cl.sh dry --ideal --radius-mm 4.5 --square e2 --to e4 --out $PWD/out/dry_ideal
  ./cl.sh check --ideal --go-hover --squares a1,h1,a8,h8,d4,e5,a4,h5,d1,e8,c3,f6,c6,f3,b2,g7,b7,g2 --fen "8/8/8/8/8/8/8/8 w - - 0 1" --out $PWD/out/sweep_ideal

REAL ARM (someone at the robot, hand on the power switch, and the rig's controller agrees; --fen = the board as it really stands):
  one hover, nothing else:
    ./cl.sh check --hover --go-hover --i-am-at-the-robot --fen "8/8/8/8/8/8/8/8 w - - 0 1" --squares d4 --out $PWD/out/check_d4
  calibration sweep, EMPTY board, 18 squares at two heights (36 hovers; about 6 min of planning on top of the motion):
    ./cl.sh check --hover --go-hover --i-am-at-the-robot --fen "8/8/8/8/8/8/8/8 w - - 0 1" --heights-mm 80,120 \
        --squares a1,h1,a8,h8,d4,e5,a4,h5,d1,e8,c3,f6,c6,f3,b2,g7,b7,g2 --out $PWD/out/sweep_real
    -> out/sweep_real/check.json (joints, FK and vision camera poses per hover) + one frame per hover
  one pawn (values of THIS piece set, measured at the rig):
    ./cl.sh pick --execute --i-am-at-the-robot --fen "8/8/8/8/8/8/4P3/8 w - - 0 1" --square e2 --to e4 --open-deg D --close-deg C --radius-mm R --out $PWD/out/pick_e2e4
Always give an absolute --out (cl.sh works from the checkout). Models run on the CPU here (corners 60 ms, pieces 130 ms a frame).
frame_read.py = both models on saved wrist frames (no camera).
