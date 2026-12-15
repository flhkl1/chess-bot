"""Board-corner model: an image in, a heatmap of the board's inner corners (where four squares meet) out, plus each corner's sub-pixel offset.

Encoder: the YOLO11s backbone (layers 0-10, COCO-pretrained weights from yolo11s-pose.pt): features at 1/4, 1/8, 1/16 and 1/32 of the
input. Decoder: a small top-down path (each level upsampled and added to the finer one) back to 1/4. Heads at 1/4: corner logit (1 channel)
and offset inside the cell (2 channels). Fully convolutional: any input size that is a multiple of 32.
Decoding (decode below): local maxima of the heatmap above a threshold; position = (cell + 0.5 + offset) * 4 px.
"""
import torch
import torch.nn as nn
import torch.nn.functional as F

TAPS = (2, 4, 6, 10)  # backbone layers giving 1/4, 1/8, 1/16, 1/32


def conv(ci, co, k=3):
    return nn.Sequential(nn.Conv2d(ci, co, k, padding=k // 2, bias=False), nn.BatchNorm2d(co), nn.SiLU(inplace=True))


class CornerNet(nn.Module):
    def __init__(self, yolo_weights=None, width=96):
        super().__init__()
        from ultralytics import YOLO

        y = YOLO(yolo_weights or "yolo11s-pose.pt").model
        self.backbone = nn.ModuleList(list(y.model)[: TAPS[-1] + 1])
        with torch.no_grad():
            chans = [f.shape[1] for f in self._taps(torch.zeros(1, 3, 64, 64))]
        self.lat = nn.ModuleList(nn.Conv2d(c, width, 1) for c in chans)
        self.smooth = nn.ModuleList(conv(width, width) for _ in chans[:-1])
        self.head = nn.Sequential(conv(width, width), conv(width, width))
        self.heat = nn.Conv2d(width, 1, 1)
        self.off = nn.Conv2d(width, 2, 1)
        nn.init.constant_(self.heat.bias, -4.6)  # start near p = 0.01

    def _taps(self, x):
        out = []
        for i, m in enumerate(self.backbone):
            x = m(x)
            if i in TAPS:
                out.append(x)
        return out

    def forward(self, x):
        f = self._taps(x)
        y = self.lat[-1](f[-1])
        for k in range(len(f) - 2, -1, -1):
            y = F.interpolate(y, size=f[k].shape[-2:], mode="nearest") + self.lat[k](f[k])
            y = self.smooth[k](y)
        y = self.head(y)
        return self.heat(y), torch.tanh(self.off(y)) * 0.75


@torch.no_grad()
def decode(heat_logit, off, thr=0.3, stride=4):
    """Corners (n, 3): x, y in input pixels and the score, for one image (heat_logit (1, h, w), off (2, h, w))."""
    p = torch.sigmoid(heat_logit)
    peak = (p == F.max_pool2d(p[None], 3, 1, 1)[0]) & (p > thr)
    _, ys, xs = torch.nonzero(peak, as_tuple=True)
    x = (xs.float() + 0.5 + off[0, ys, xs]) * stride
    y = (ys.float() + 0.5 + off[1, ys, xs]) * stride
    return torch.stack([x, y, p[0, ys, xs]], 1)
