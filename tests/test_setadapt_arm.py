"""Every read of the set-adaptation fine-tune arm must run in eval mode (cb-nza0). A train-mode read applied the head's Dropout(0.2) to the
base and wrong-set controls (found 2026-11-29 by the base-read equality check in arm_score.py, before any scored numbers were seen)."""
import os, sys
import numpy as np
import pytest
import torch
import torch.nn as nn

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src", "pieces", "setadapt"))
try:
    import chesscog_arm as C
except Exception as e:  # needs timm + the reader code; skipped where they are not importable
    pytest.skip(f"chesscog_arm not importable: {e}", allow_module_level=True)


class Stub(nn.Module):
    """Mimics Net13: .net with head (Dropout) and cls."""

    def __init__(self):
        super().__init__()
        self.net = nn.Module()
        self.net.head = nn.Sequential(nn.Linear(8, 8), nn.Dropout(0.5))
        self.net.cls = nn.Linear(8, 13)
        self.net.features = lambda crops: crops
        self.net.cut_upright = None


def test_read_is_eval_and_deterministic(monkeypatch):
    monkeypatch.setattr(C, "crops_of", lambda net, x, nad: x)
    monkeypatch.setattr(torch.Tensor, "cuda", lambda self, *a, **k: self, raising=False)
    net = Stub()
    net.train()  # the bug: a freshly built Net13 is in train mode
    x = torch.randn(64, 8)
    canv = [(x, None, np.arange(64))] * 3
    a = C.read(net, canv)
    assert not net.training, "read() must leave the net in eval mode"
    assert np.array_equal(a[0], a[1]) and np.array_equal(a[1], a[2]), "reads differ: dropout active"
    net.eval()
    assert np.array_equal(a, C.read(net, canv)), "read differs from a fresh eval-mode read"
