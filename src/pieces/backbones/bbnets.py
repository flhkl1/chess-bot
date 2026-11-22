"""Backbone zoo for the foundation-model comparison (issue #58). ONE per-square crop classifier, many pretrained trunks (all through timm).

BackboneNet has the same interface as stress/crop_models.CropNet (forward(canvas, nadir) -> dict(type (B,64,7), emb (B,64,8), lum (B,64), occ (B,64)); the
upright crop is cut by CropNet.cut_upright), so every scorer in the repo takes `--arch bb:<name>` (crop_models.make_net dispatches here).
Recipe parts shared by all trunks: upright crop 182x140 resampled to the trunk's patch grid (multiple of the patch size), the trunk's OWN mean/std,
features = concat(pooled head feature, mean of patch tokens) (ConvNets: global-average pool only), the same MLP head as CropNet, layer-wise LR decay from the
timm group matcher, optional LoRA (peft) on the attention/MLP linears.
"""
import os
import sys

import timm
import torch
import torch.nn as nn
import torch.nn.functional as F

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "real", "stress"), os.path.join(HERE, ".."), os.path.join(HERE, "..", "..")]
from crop_models import CropNet, boxes_for  # noqa: E402

# short name -> (timm model, family, params in M); every trunk is pretrained on something different (see README)
ZOO = {
    "dinov2_s": ("vit_small_patch14_dinov2.lvd142m", "dinov2"),
    "dinov2_b": ("vit_base_patch14_dinov2.lvd142m", "dinov2"),
    "dinov2_l": ("vit_large_patch14_dinov2.lvd142m", "dinov2"),
    "dinov2_g": ("vit_giant_patch14_dinov2.lvd142m", "dinov2"),
    "dinov3_s": ("vit_small_patch16_dinov3.lvd1689m", "dinov3"),
    "dinov3_b": ("vit_base_patch16_dinov3.lvd1689m", "dinov3"),
    "dinov3_l": ("vit_large_patch16_dinov3.lvd1689m", "dinov3"),
    "siglip2_b": ("vit_base_patch16_siglip_256.v2_webli", "siglip2"),
    "siglip2_l": ("vit_large_patch16_siglip_256.v2_webli", "siglip2"),
    "clip_l": ("vit_large_patch14_clip_224.openai", "clip"),
    "eva02_b": ("eva02_base_patch14_224.mim_in22k", "eva02"),
    "eva02_l": ("eva02_large_patch14_224.mim_m38m", "eva02"),
    "convnextv2_b": ("convnextv2_base.fcmae_ft_in22k_in1k", "convnext"),
    "convnextv2_l": ("convnextv2_large.fcmae_ft_in22k_in1k", "convnext"),
}


def input_hw(model):
    """crop (182,140) -> multiple of the patch size (14: exact; 16: 192x144; ConvNeXt stride 32: 192x160)"""
    p = model.patch_embed.patch_size[0] if hasattr(model, "patch_embed") else 32
    if p == 14:
        return 182, 140
    return (round(182 / p) * p, round(140 / p) * p) if p == 16 else (192, 160)


class BackboneNet(nn.Module):  # nn.Module
    cut_upright = CropNet.cut_upright

    def __init__(self, name, pretrained=True, grad_ckpt=False):
        super().__init__()
        self.crop, self.frozen, self.backbone_name = "upright", False, name
        self.out_hw, self.needs_nadir = (182, 140), True
        self.register_buffer("boxes", boxes_for("upright"))
        tname, self.family = ZOO[name]
        kw = {} if self.family == "convnext" else {"dynamic_img_size": True}
        self.bb = timm.create_model(tname, pretrained=pretrained, num_classes=0, **kw)
        if grad_ckpt:
            self.bb.set_grad_checkpointing(True)
        cfg = self.bb.pretrained_cfg
        self.register_buffer("mean", torch.tensor(cfg["mean"]).view(1, 3, 1, 1))
        self.register_buffer("std", torch.tensor(cfg["std"]).view(1, 3, 1, 1))
        self.in_hw = input_hw(self.bb)
        self.conv = self.family == "convnext"
        with torch.no_grad():
            d = self.features(torch.zeros(1, 3, *self.out_hw)).shape[1]
        self.head = nn.Sequential(nn.Linear(d, 512), nn.ReLU(True), nn.Dropout(0.2))
        self.cls, self.emb, self.lum, self.occ = nn.Linear(512, 7), nn.Linear(512, 8), nn.Linear(512, 1), nn.Linear(512, 1)

    def features(self, x01):
        """x01: (N,3,182,140) RGB in [0,1] -> (N,D)"""
        x = F.interpolate(x01, size=self.in_hw, mode="bilinear", align_corners=False) if tuple(self.in_hw) != tuple(x01.shape[-2:]) else x01
        x = (x - self.mean.to(x.dtype)) / self.std.to(x.dtype)
        f = self.bb.forward_features(x)
        pooled = self.bb.forward_head(f, pre_logits=True)
        if self.conv:
            return pooled
        return torch.cat([pooled, f[:, self.bb.num_prefix_tokens :].mean(1)], 1)

    def forward(self, canvas, nadir, sq=None):
        """sq: optional (B,K) square indices (training subsample); outputs then have K squares instead of 64"""
        B = canvas.shape[0]
        x = (canvas * 0.25 + 0.5)[:, [2, 1, 0]]
        crops = self.cut_upright(x.float(), nadir)  # (B*64,3,H,W) in [0,1]
        if sq is not None:
            crops = crops.view(B, 64, *crops.shape[1:]).gather(1, sq.view(B, -1, 1, 1, 1).expand(-1, -1, *crops.shape[1:])).flatten(0, 1)
        K = crops.shape[0] // B
        h = self.head(self.features(crops)).view(B, K, -1)
        return {"type": self.cls(h), "emb": F.normalize(self.emb(h), dim=-1), "lum": self.lum(h).squeeze(-1), "occ": self.occ(h).squeeze(-1)}


def make_backbone_net(arch, pretrained=False):
    """arch 'bb:<zoo name>' (scorers: random init, the checkpoint is loaded afterwards)"""
    return BackboneNet(arch.split(":", 1)[1], pretrained=pretrained)


def param_groups(net, lr_head, lr_bb, llrd, wd=0.05):
    """head at lr_head; trunk at lr_bb for the top block, decayed by `llrd` per block going down (timm group matcher; llrd=1 -> uniform)."""
    from timm.optim import param_groups_layer_decay

    head = [p for n, p in net.named_parameters() if not n.startswith("bb.") and p.requires_grad]
    groups = [{"params": head, "lr": lr_head, "weight_decay": 1e-4}]
    if llrd < 1:
        for g in param_groups_layer_decay(net.bb, weight_decay=wd, layer_decay=llrd):
            g["lr"] = lr_bb * g.pop("lr_scale")
            g["params"] = [p for p in g["params"] if p.requires_grad]
            groups.append(g)
    else:
        groups.append({"params": [p for p in net.bb.parameters() if p.requires_grad], "lr": lr_bb, "weight_decay": wd})
    return [g for g in groups if g["params"]]
