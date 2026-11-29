import sys
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "pieces" / "reader2"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "pieces"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "pieces" / "backbones"))
import train_type as T


def test_range_shape_and_independence_per_crop():
    torch.manual_seed(0)
    x = torch.rand(1, 3, 20, 16).repeat(64, 1, 1, 1)  # 64 identical crops
    y = T.colour_randomise(x)
    assert y.shape == x.shape and y.min() >= 0 and y.max() <= 1
    assert (y[0] - y[1]).abs().max() > 1e-3 and len({round(float(v.mean()), 3) for v in y}) > 20  # every crop got its own draw


def test_greyscale_and_inversion_both_occur_and_structure_is_kept():
    torch.manual_seed(1)
    x = torch.rand(400, 3, 8, 8)
    y = T.colour_randomise(x)
    chroma = (y.max(1).values - y.min(1).values).mean((1, 2))
    assert 0.1 < float((chroma < 1e-3).float().mean()) < 0.5  # about a quarter greyscale
    xl = x.mean(1).flatten(1); yl = y.mean(1).flatten(1)
    corr = torch.stack([torch.corrcoef(torch.stack([a, b]))[0, 1] for a, b in zip(xl, yl)])
    assert (corr < -0.5).float().mean() > 0.15 and (corr > 0.5).float().mean() > 0.4  # inverted and non-inverted crops
