"""The piece reader of the robot pipeline: ONE per-square classifier, trunk chosen here (#58, #59).

  default : DINOv2-L fine-tuned on the #59 combined data (305 M params, 311 ms per board on the laptop RTX 4060; Fenit 55% / ChessQ-50 32% exact boards)
  fast    : DINOv2-B on the same data (87 M, 98 ms per board; Fenit 47% / ChessQ-50 30%)
Weights are never committed: `bash scripts/get_checkpoint.sh --pieces default` (or `fast`) copies them to checkpoints/pieces/<name>/squares.pt.
  from pieces.reader import load_reader; net = load_reader()          # default; load_reader("fast"); env CHESS_PIECE_READER=fast also selects it
The returned net has the scorers' interface (see src/pieces/backbones/bbnets.py: forward(canvas, nadir, ...) -> type/emb/lum/occ); fp16 weights are loaded into an fp32 net.
"""
import os
from pathlib import Path

READERS = {
    "default": {"name": "dinov2_l_combined", "arch": "bb:dinov2_l"},
    "fast": {"name": "dinov2_b_combined", "arch": "bb:dinov2_b"},
}
ROOT = Path(__file__).resolve().parents[2]


def checkpoint_path(which: str = "default") -> Path:
    which = os.environ.get("CHESS_PIECE_READER", which) if which == "default" else which
    if which not in READERS:
        raise KeyError(f"unknown piece reader {which!r}; choose from {sorted(READERS)}")
    return ROOT / "checkpoints" / "pieces" / READERS[which]["name"] / "squares.pt"


def load_reader(which: str = "default", device: str = "cpu"):
    import sys

    import torch

    which = os.environ.get("CHESS_PIECE_READER", which) if which == "default" else which
    ck = checkpoint_path(which)
    if not ck.exists():
        raise FileNotFoundError(f"{ck} missing: run `bash scripts/get_checkpoint.sh --pieces {which}`")
    sys.path[:0] = [str(Path(__file__).resolve().parent / "real" / "stress")]
    from crop_models import make_net

    net = make_net(READERS[which]["arch"])
    net.load_state_dict({k: v.float() if v.is_floating_point() else v for k, v in torch.load(ck, map_location="cpu").items()})
    return net.to(device).eval()
