#!/bin/bash
# Colab job (cb-58, #59): retrain ONE trunk on the #59 combined manifests with the recipe of the tier-1 runs. Run by colab_job.py: JOB_CMD='bash /content/drive/MyDrive/chess_data/backbones/colab_combined.sh dinov2_l'
# Args: ARCH [VAL manifest relative to chess_data, default 514 boards like the tier-1 val of 445]. Needs on Drive: backbones/{code_v2.tar,data_train.tar}, images_combined.tar (images/... of every manifest row), manifests_v2/{combined_train,combined_val_sub5}.jsonl. Output: Drive backbones/out/run_<arch>_combined (squares.pt, history.json, squares_partial.pt).
set -e
A=${1:-dinov2_l}; VAL=${2:-manifests_v2/combined_val_sub5.jsonl}; D=/content/drive/MyDrive/chess_data; B=$D/backbones; O=$B/out/run_${A}_combined
echo "[phase] setup $(date +%T)"
mkdir -p /content/repo /content/imgs $O
tar xf $B/code_v2.tar -C /content/repo
cp $B/data_train.tar /content/ && tar xf /content/data_train.tar -C /content/repo && rm /content/data_train.tar
cp $D/images_combined.tar /content/ && tar xf /content/images_combined.tar -C /content/imgs && rm /content/images_combined.tar
pip -q install timm peft scipy python-chess 2>&1 | tail -1
df -h /content | tail -1
cd /content/repo
echo "[phase] train $(date +%T)"
python -u src/pieces/backbones/train.py --root /content/repo --manifest $D/manifests_v2/combined_train.jsonl --val_manifest $D/$VAL --image_root /content/imgs \
  --bs 8 --k 24 --epochs 3 --workers 10 --grad_ckpt --save_best --out $O --arch $A
echo "[phase] done $(date +%T)"
