#!/usr/bin/env bash
# Answer the open question of the running calibration (scripts/long_arm/calibrate.sh) from another shell:
#   scripts/long_arm/calib_answer.sh 'f+2 r-1'      # a jog
#   scripts/long_arm/calib_answer.sh ''             # Enter
# The answer carries the question's id: if the question changed meanwhile, the procedure refuses it (stale).
S="${CALIB_SESSION:-$(cat "$HOME/Desktop/chess/run_logs/calib/LATEST" 2>/dev/null)}"
[ -n "$S" ] && [ -f "$S/status.json" ] || { echo "no calibration session"; exit 1; }
id=$(python3 -c "import json,sys; d=json.load(open(sys.argv[1])); print(d.get('prompt_id','') if d.get('waiting') else '')" "$S/status.json")
[ -n "$id" ] || { echo "no open question in $S"; exit 1; }
printf '%s %s\n' "$id" "${1:-}" > "$S/answer.tmp" && mv -f "$S/answer.tmp" "$S/answer"
echo "answered Q$id: '${1:-}'"
