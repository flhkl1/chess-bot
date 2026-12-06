#!/usr/bin/env bash
# Train the ACT grasp policy on the teleop demos (docs/act_teleop/PROTOCOL.md), with LeRobot 0.6.1's lerobot-train.
#
#   bash src/policy/act_grasp/train_act.sh                         # all of act_grasp_v1 -> outputs/act_grasp/full
#   bash src/policy/act_grasp/train_act.sh --half                  # first 5 of every block (the data-scaling check)
#   bash src/policy/act_grasp/train_act.sh --resume full           # continue a run from its last checkpoint
#   bash src/policy/act_grasp/train_act.sh --policy smolvla        # the fallback (needs `pip install 'lerobot[smolvla]'`)
#   bash src/policy/act_grasp/train_act.sh --dry-run               # print the command only
# Options: --dataset local/act_grasp_v1  --name NAME  --steps 60000  --batch 8  --save-every 10000  --device cuda
#
# On the team laptop GPU jobs go through dibs (CONTRIBUTING.md section 4), e.g.
#   dibs submit --cpus 4 --mem 16 --vram 8 --time 6h -- bash src/policy/act_grasp/train_act.sh
# Keep the lid open: a suspended laptop freezes CUDA. Checkpoints land every --save-every steps, so a stopped run
# resumes with --resume NAME.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../../.." && pwd)"

DATASET=local/act_grasp_v1
POLICY=act
NAME=""
STEPS=60000
BATCH=8
SAVE=10000
DEVICE=cuda
HALF=0
RESUME=""
DRY=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dataset) DATASET="$2"; shift 2 ;;
    --policy) POLICY="$2"; shift 2 ;;
    --name) NAME="$2"; shift 2 ;;
    --steps) STEPS="$2"; shift 2 ;;
    --batch) BATCH="$2"; shift 2 ;;
    --save-every) SAVE="$2"; shift 2 ;;
    --device) DEVICE="$2"; shift 2 ;;
    --half) HALF=1; shift ;;
    --resume) RESUME="$2"; shift 2 ;;
    --dry-run) DRY=1; shift ;;
    -h|--help) sed -n '2,15p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
done

if [[ -z "${HF_LEROBOT_HOME:-}" ]]; then
  echo "HF_LEROBOT_HOME is not set: run  source setup/env.sh  first (datasets live in data/lerobot/)" >&2
  exit 1
fi

if [[ -n "$RESUME" ]]; then
  CFG="$ROOT/outputs/act_grasp/$RESUME/checkpoints/last/pretrained_model/train_config.json"
  [[ -f "$CFG" ]] || { echo "no checkpoint to resume: $CFG" >&2; exit 1; }
  CMD=(lerobot-train --config_path="$CFG" --resume=true)
else
  if [[ -z "$NAME" ]]; then
    NAME=$([[ $HALF == 1 ]] && echo half || echo full)
    [[ "$POLICY" != act ]] && NAME="${POLICY}_${NAME}"
  fi
  OUT="$ROOT/outputs/act_grasp/$NAME"
  [[ -e "$OUT" ]] && { echo "$OUT exists: pick another --name, or --resume $NAME" >&2; exit 1; }
  CMD=(lerobot-train
       --dataset.repo_id="$DATASET"
       --output_dir="$OUT"
       --job_name="act_grasp_$NAME"
       --batch_size="$BATCH"
       --steps="$STEPS"
       --save_freq="$SAVE"
       --log_freq=200
       --wandb.enable=false)
  if [[ "$POLICY" == act ]]; then
    # ACT defaults (chunk 100 = 3.3 s at 30 fps, ResNet-18 ImageNet backbone, VAE, lr 1e-5) are the ones from the
    # ACT paper and suit a 8-15 s grasp. Inference settings (temporal ensembling) are chosen at rollout time.
    CMD+=(--policy.type=act --policy.device="$DEVICE" --policy.push_to_hub=false)
  elif [[ "$POLICY" == smolvla ]]; then
    # Starts from the SO-100/101-pretrained base; uses the dataset's task string ("Pick up the piece").
    CMD+=(--policy.path=lerobot/smolvla_base --policy.device="$DEVICE" --policy.push_to_hub=false)
  else
    echo "unknown --policy $POLICY (act or smolvla)" >&2; exit 2
  fi
  if [[ $HALF == 1 ]]; then
    LABELS="${HF_LEROBOT_HOME:-$ROOT/data/lerobot}/$DATASET/meta/episode_labels.csv"   # recorded order may not be CSV order
    EPS=$(python "$HERE/schedule.py" subset --round 1 --per-block 5 $([[ -f $LABELS ]] && echo --labels "$LABELS"))
    CMD+=(--dataset.episodes="$EPS")
  fi
fi

echo "${CMD[*]}"
[[ $DRY == 1 ]] && exit 0
exec "${CMD[@]}"
