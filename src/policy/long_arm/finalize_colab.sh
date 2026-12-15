#!/usr/bin/env bash
# Colab: merge the four border parts, zip, copy parts and the merged dataset to Drive. Run after all four collect processes have exited.
set -euo pipefail
NAME=king_reach_long57; L=/content/lerobot_data/local; D=/content/drive/MyDrive/chess_pi05
pgrep -f collect_mac >/dev/null && { echo "collect still running"; exit 1; }
python3 /content/chess-bot/src/policy/long_arm/merge_datasets.py --out $L/$NAME $L/${NAME}_b15 $L/${NAME}_b25 $L/${NAME}_b35 $L/${NAME}_b51
mkdir -p $D/${NAME}_parts
for b in 15 25 35 51; do (cd $L/${NAME}_b$b && zip -q -r -0 $D/${NAME}_parts/${NAME}_b$b.zip .); done
(cd $L/$NAME && zip -q -r -0 /content/$NAME.zip . && cp /content/$NAME.zip $D/$NAME.zip)
ls -la $D/$NAME.zip
python3 - <<'P'
import json
from collections import Counter
oc = json.load(open("/content/lerobot_data/local/king_reach_long57/meta/outcomes.json"))["outcomes"]
print("episodes", len(oc), Counter(oc.values()))
P
