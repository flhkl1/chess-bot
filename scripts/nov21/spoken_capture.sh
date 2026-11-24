#!/usr/bin/env bash
# Run calib_autocapture.py and read its progress aloud (spd-say).
# usage: spoken_capture.sh <camera name> <spoken name> <by-id source> [extra args...]
cam="$1"; spoken="$2"; src="$3"; shift 3
cd ~/Desktop/chess/chess-bot || exit 1
rm -rf "calib/photos/$cam"
spd-say -w "Calibrating the $spoken camera. Move the board slowly, and hold each pose still for half a second."
~/.local/share/uv/tools/lelab/bin/python -u -I src/robot/calib_autocapture.py --camera "$cam" --source "$src" \
    --square_mm 30 "$@" 2>&1 | while IFS= read -r line; do
  echo "$line"
  case "$line" in
    *"kept "*)
      n=$(sed -E 's/.*kept +([0-9]+)\/([0-9]+).*/\1 of \2/' <<<"$line")
      need=$(sed -E 's/.*still empty: //' <<<"$line" | tr '-' ' ')
      if [ "$need" = "none" ]; then spd-say "Kept $n. All areas covered. Now vary the tilt and distance."
      else spd-say "Kept $n. Still need: $need."; fi ;;
    *"RMS reprojection"*)
      rms=$(sed -E 's/.*RMS reprojection ([0-9.]+) px.*/\1/' <<<"$line")
      spd-say -w "Done. The $spoken camera calibration error is $rms pixels." ;;
  esac
done
