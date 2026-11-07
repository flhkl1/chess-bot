#!/usr/bin/env bash
# Upload the sim demos generated on the Mac to a private Hugging Face dataset, for the Colab notebook.
#   hf auth login                      # once, with a WRITE token
#   bash src/policy/upload_dataset.sh <hf_username> [local_name] [hub_name]
set -euo pipefail
USER_NS=${1:?usage: upload_dataset.sh <hf_username> [local_name] [hub_name]}
LOCAL_NAME=${2:-king_reach}
HUB_NAME=${3:-so101-king-reach-sim-n400}
ROOT="$(cd "$(dirname "$0")/../.." && pwd)/data/lerobot/local/${LOCAL_NAME}"
test -d "$ROOT" || { echo "no dataset at $ROOT"; exit 1; }
hf repos create "${USER_NS}/${HUB_NAME}" --repo-type dataset --private --exist-ok
hf upload "${USER_NS}/${HUB_NAME}" "$ROOT" --repo-type dataset
echo "done: set HF_DATASET = \"${USER_NS}/${HUB_NAME}\" in the notebook"
