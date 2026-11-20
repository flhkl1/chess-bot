#!/bin/bash
# One export job per game (at most ~60 episodes): every process starts fresh, so the ~20 MB/episode of worker growth never adds up, and the
# jobs run in parallel. Output: data/ikteach/ds_<chunk>_<game>_pNN parts (25 episodes each), merged later with merge_datasets.py.
#   [PINDIR=<pin dir for the games' ik_chess>] [CRF=38] src/ikteach/submit_exports.sh <chunk dir name> <game names, e.g. g010 g011 ...>
set -e
R=$(cd "$(dirname "$0")/../.." && pwd)
PY=${PY:-/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python}
PIN=${PINDIR:-$R/data/ikteach/pin}
CH=$1; shift
for g in "$@"; do
  dibs submit --retry --cpus 2 --mem 7500M --vram 700M --time 60m --name "export-$CH-$g" -- env MUJOCO_GL=egl IK_WRIST_HW=$(python3 -c "import json;print((json.load(open('$R/data/ikteach/$CH/${g}_perturb.json')).get('wrist_mount') or {}).get('ik_wrist_hw','0'))") $PY "$R/src/ikteach/export_lerobot.py" \
    --ik-root "$PIN/ik_chess" --prefix "$R/data/ikteach/$CH/$g" --out "$R/data/ikteach/ds_${CH}_$g" --workers 1 --crf ${CRF:-38} --part-size 25 | grep Job
done
