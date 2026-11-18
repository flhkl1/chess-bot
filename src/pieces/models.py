# ruff: noqa: E741, SIM115, B007, B905, F841
"""BoardNet (grid-intersection heatmaps) and SquareNet (per-square type / side embedding / occluded)."""

import torch
import torch.nn as nn
import torch.nn.functional as F
import torchvision
from torchvision.ops import roi_align

from data import MARG_TOP, MARG_X, S


def _resnet():
    return torchvision.models.resnet18(weights="IMAGENET1K_V1")


class BoardNet(nn.Module):
    """ResNet-18 + FPN-ish decoder -> 2 heatmaps at stride 4: [all 81 grid intersections, 4 outer corners]."""

    def __init__(self):
        super().__init__()
        r = _resnet()
        self.stem = nn.Sequential(r.conv1, r.bn1, r.relu, r.maxpool)
        self.l1, self.l2, self.l3, self.l4 = r.layer1, r.layer2, r.layer3, r.layer4
        self.lat = nn.ModuleList([nn.Conv2d(c, 128, 1) for c in (64, 128, 256, 512)])
        self.head = nn.Sequential(
            nn.Conv2d(128, 128, 3, padding=1), nn.BatchNorm2d(128), nn.ReLU(True), nn.Conv2d(128, 2, 1)
        )

    def forward(self, x):
        c1 = self.l1(self.stem(x))
        c2 = self.l2(c1)
        c3 = self.l3(c2)
        c4 = self.l4(c3)
        p = self.lat[3](c4)
        for lat, c in ((self.lat[2], c3), (self.lat[1], c2), (self.lat[0], c1)):
            p = F.interpolate(p, size=c.shape[-2:], mode="bilinear", align_corners=False) + lat(c)
        return self.head(p)


def cell_boxes():
    """ROI boxes (x0,y0,x1,y1) in canvas px for the 64 cells (row-major from the canvas top-left)."""
    b = []
    for rc in range(8):
        for cc in range(8):
            b.append(
                (
                    (MARG_X + cc - 0.5) * S,
                    (MARG_TOP + rc - 1.2) * S,
                    (MARG_X + cc + 1.5) * S,
                    (MARG_TOP + rc + 1.3) * S,
                )
            )
    return torch.tensor(b, dtype=torch.float32)


class SquareNet(nn.Module):
    """Shared ResNet-18 trunk (to stride 16) over the whole rectified board; ROI-align per square (square + 2.4
    squares of headroom + 0.9 square of context each side); heads: type(7), side embedding(8), luminance(1), occluded(1)."""

    def __init__(self, emb=8):
        super().__init__()
        r = _resnet()
        self.trunk = nn.Sequential(r.conv1, r.bn1, r.relu, r.maxpool, r.layer1, r.layer2, r.layer3)
        self.register_buffer("boxes", cell_boxes())
        self.roi = nn.Sequential(nn.Conv2d(256, 128, 3, padding=1), nn.BatchNorm2d(128), nn.ReLU(True))
        self.fc = nn.Sequential(nn.Flatten(), nn.Linear(128 * 14 * 10, 512), nn.ReLU(True), nn.Dropout(0.2))
        self.cls = nn.Linear(512, 7)
        self.emb = nn.Linear(512, emb)
        self.lum = nn.Linear(512, 1)
        self.occ = nn.Linear(512, 1)

    def forward(self, x):
        B = x.shape[0]
        f = self.trunk(x)
        boxes = [self.boxes] * B
        roi = roi_align(f, boxes, output_size=(14, 10), spatial_scale=1 / 16, sampling_ratio=2, aligned=True)
        h = self.fc(self.roi(roi))
        h = h.view(B, 64, -1)
        return {
            "type": self.cls(h),
            "emb": F.normalize(self.emb(h), dim=-1),
            "lum": self.lum(h).squeeze(-1),
            "occ": self.occ(h).squeeze(-1),
        }
