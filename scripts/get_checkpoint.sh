#!/usr/bin/env bash
# Download the trained pi0.5 checkpoint from the team's Google Drive folder "chess_pi05" (shared by Jack).
# Only what running it needs: pretrained_model/ (~9.4 GB). The optimizer state (train_state.pt, 6.6 GB)
# is left on Drive; it is only needed to resume that training run.
#
#   bash scripts/get_checkpoint.sh                 # first rclone remote of type "drive"
#   bash scripts/get_checkpoint.sh --remote gdrive --run pi05_king_reach_v1 --step 006400
#   bash scripts/get_checkpoint.sh --dry-run       # list what would be copied
#
#   bash scripts/get_checkpoint.sh --pieces default   # piece reader: DINOv2-L on the combined data (611 MB) -> checkpoints/pieces/dinov2_l_combined/squares.pt
#   bash scripts/get_checkpoint.sh --pieces fast      # DINOv2-B (175 MB) -> checkpoints/pieces/dinov2_b_combined/squares.pt  (see src/pieces/reader.py)
#
# Needs rclone with a Google Drive remote (rclone config) whose account can see the shared folder.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
REMOTE="" RUN=pi05_king_reach_v1 STEP=006400 DRY="" PIECES=""
while [ $# -gt 0 ]; do
  case "$1" in
    --remote) REMOTE="$2"; shift 2 ;;
    --run) RUN="$2"; shift 2 ;;
    --step) STEP="$2"; shift 2 ;;
    --pieces) PIECES="$2"; shift 2 ;;
    --dry-run) DRY="--dry-run"; shift ;;
    *) echo "unknown option $1"; exit 1 ;;
  esac
done
if [ -z "$REMOTE" ]; then
  for r in $(rclone listremotes); do
    if rclone config show "${r%:}" | grep -q '^type = drive'; then REMOTE="${r%:}"; break; fi
  done
fi
[ -n "$REMOTE" ] || { echo "no Google Drive remote: run 'rclone config' first"; exit 1; }

if [ -n "$PIECES" ]; then  # piece-recognition reader (#58): the weights live in the team Drive folder chess_data/backbones/out (the owner must share it)
  case "$PIECES" in default) N=dinov2_l_combined ;; fast) N=dinov2_b_combined ;; *) echo "--pieces default|fast"; exit 1 ;; esac
  SRC="$REMOTE:chess_data/backbones/out/run_$N"; DST="$ROOT/checkpoints/pieces/$N"
  echo "from $SRC"; echo "to   $DST"
  mkdir -p "$DST"; rclone copy "$SRC" "$DST" --include squares.pt --include history.json --progress $DRY
  [ -n "$DRY" ] || echo "done. from pieces.reader import load_reader"
  exit 0
fi
SRC="$REMOTE:chess_pi05/$RUN/checkpoints/$STEP/pretrained_model"
DST="$ROOT/checkpoints/$RUN/pretrained_model"
free_gb=$(df -BG --output=avail "$ROOT" | tail -1 | tr -dc '0-9')
echo "from $SRC"
echo "to   $DST   (free disk: ${free_gb} GB, needed ~10 GB)"
if [ -z "$DRY" ] && [ "$free_gb" -lt 12 ]; then echo "not enough free disk space; stopping"; exit 1; fi
mkdir -p "$DST"
rclone copy "$SRC" "$DST" --drive-shared-with-me --progress $DRY
[ -n "$DRY" ] || echo "done. run_policy.py finds it at checkpoints/$RUN (or pass --ckpt)"
