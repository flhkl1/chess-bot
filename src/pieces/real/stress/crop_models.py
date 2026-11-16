# ruff: noqa: SIM115
"""Per-square CROP classifiers for the backbone comparison (T2) and the crop-shape test (T3). Same interface as models.SquareNet: forward(canvas) with the
rectified 640x640 board canvas -> dict(type (B,64,7), emb (B,64,8), lum (B,64), occ (B,64)). Each square is cut from the canvas by roi_align:
  crop='current' : the SquareNet ROI (square + 2.4 squares up + 0.9 each side) = 2.8 x 3.7 squares, resized to 182x140 px
  crop='tight'   : the square only (1.0 x 1.0 squares plus 0.1 margin), resized to 140x140
backbone: 'r18' (torchvision ResNet-18, ImageNet) or 'dinos' (DINOv2 ViT-S/14, HF facebook/dinov2-small, Apache-2.0); frozen=True keeps the backbone fixed
(features computed without gradients, only the MLP head trains). Channels are flipped BGR->RGB and ImageNet-normalised for both backbones."""
import os
import sys

import torch
import torch.nn as nn
import torch.nn.functional as F
import torchvision
from torchvision.ops import roi_align

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "..")]
from data import MARG_TOP, MARG_X, S

MEAN = torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1)
STD = torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1)


def boxes_for(crop):
    b = []
    for rc in range(8):
        for cc in range(8):
            if crop == "current":
                b.append(((MARG_X + cc - 0.9) * S, (MARG_TOP + rc - 2.4) * S, (MARG_X + cc + 1.9) * S, (MARG_TOP + rc + 1.3) * S))
            elif crop == "tight":
                b.append(((MARG_X + cc - 0.1) * S, (MARG_TOP + rc - 0.1) * S, (MARG_X + cc + 1.1) * S, (MARG_TOP + rc + 1.1) * S))
            else:
                raise ValueError(crop)
    return torch.tensor(b, dtype=torch.float32)


class CropNet(nn.Module):
    def __init__(self, backbone="r18", crop="current", frozen=False):
        super().__init__()
        self.crop, self.frozen, self.backbone_name = crop, frozen, backbone
        self.out_hw = (182, 140) if crop == "current" else (140, 140)
        self.register_buffer("boxes", boxes_for(crop))
        if backbone == "r18":
            r = torchvision.models.resnet18(weights="IMAGENET1K_V1")
            r.fc = nn.Identity()
            self.bb, d = r, 512
        elif backbone == "dinos":
            from transformers import Dinov2Model

            self.bb, d = Dinov2Model.from_pretrained("facebook/dinov2-small"), 768
        else:
            raise ValueError(backbone)
        self.head = nn.Sequential(nn.Linear(d, 512), nn.ReLU(True), nn.Dropout(0.2))
        self.cls, self.emb, self.lum, self.occ = nn.Linear(512, 7), nn.Linear(512, 8), nn.Linear(512, 1), nn.Linear(512, 1)
        if frozen:
            for p in self.bb.parameters():
                p.requires_grad = False

    def features(self, x):
        if self.backbone_name == "r18":
            return self.bb(x)
        h = self.bb(pixel_values=x).last_hidden_state
        return torch.cat([h[:, 0], h[:, 1:].mean(1)], 1)

    def forward(self, canvas):
        B = canvas.shape[0]
        x = (canvas * 0.25 + 0.5)[:, [2, 1, 0]]  # undo the dataset normalisation, BGR -> RGB
        crops = roi_align(x, [self.boxes] * B, output_size=self.out_hw, spatial_scale=1.0, sampling_ratio=2, aligned=True)
        crops = (crops - MEAN.to(crops.device)) / STD.to(crops.device)
        if self.frozen:
            self.bb.eval()
            with torch.no_grad():
                f = self.features(crops)
        else:
            f = self.features(crops)
        h = self.head(f).view(B, 64, -1)
        return {"type": self.cls(h), "emb": F.normalize(self.emb(h), dim=-1), "lum": self.lum(h).squeeze(-1), "occ": self.occ(h).squeeze(-1)}


def make_net(arch):
    """arch strings: squares (the ROI SquareNet), r18-current, r18-tight, dinos-frozen-current, dinos-ft-current, dinos-ft-tight ..."""
    if arch == "squares":
        from models import SquareNet

        return SquareNet()
    parts = arch.split("-")
    bb = parts[0]
    frozen = "frozen" in parts
    crop = parts[-1]
    return CropNet(bb, crop, frozen)


def param_groups(model, lr):
    if not isinstance(model, CropNet):
        return [{"params": list(model.parameters()), "lr": lr}]
    head = [p for n, p in model.named_parameters() if not n.startswith("bb.") and p.requires_grad]
    bb = [p for p in model.bb.parameters() if p.requires_grad]
    groups = [{"params": head, "lr": lr}]
    if bb:
        groups.append({"params": bb, "lr": lr * (0.05 if model.backbone_name == "dinos" else 0.5)})
    return groups
