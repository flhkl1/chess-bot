"""Piece recogniser for the overhead camera: the multiset DINOv2 ViT-S of src/pieces (issue #5/#7) on CPU by default.

Pipeline (the same as src/pieces/probe/extract.py, but the board corners come from OUR calibration instead of a board
detector): the four playing-area corners a1,h1,h8,a8 are projected from board_model.json with the overhead camera model,
the frame is warped to the 512 px canvas (`warp_canvas`), ONE forward pass reads all 64 squares (type logits, luminance,
colour embedding), and `probe.core.posteriors` turns that into calibrated 13-class probabilities
[empty, white P N B R Q K, black p n b r q k] per square (a1 = 0, index = rank*8 + file).

Backends
  local   : torch on CPU (default; set `--device cuda` only through dibs, see below)
  remote  : a long-lived model server on localhost (`piece_server.py`), e.g. a dibs job holding the GPU:
              dibs submit --cpus 4 --mem 8G --vram 3G --time 4h -- python ik_chess/real/piece_server.py --device cuda --port 8765
            and in calib/ik_real.json  "recogniser": {"remote": "http://127.0.0.1:8765"}.
Checkpoints are not in git (results/ is a data directory): `ckpt` defaults to $IK_PIECE_CKPT or the team location."""
from __future__ import annotations

import io
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

from .paths import ROOT

TEAM_CKPT = "/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/results/pieces/multiset/cls/vits_upright/squares.pt"
CALIB = ROOT / "results" / "pieces" / "probe" / "calib.json"


def _paths():
    P = ROOT / "src" / "pieces"
    for q in (P, P / "real" / "stress", P / "real", P / "probe"):
        if str(q) not in sys.path:
            sys.path.append(str(q))


def load_calibration(path=CALIB, name="val_calibrator") -> dict:
    """Calibrated temperature / colour model of the probe study (PR #25): T, a, b, k."""
    return json.loads(Path(path).read_text())[name]


def pack(**arrs) -> bytes:
    b = io.BytesIO()
    np.savez_compressed(b, **arrs)
    return b.getvalue()


def unpack(buf: bytes) -> dict:
    return dict(np.load(io.BytesIO(buf), allow_pickle=False))


class LocalNet:
    """The ViT-S read of one board image given its four corners (pixels, a1,h1,h8,a8). Returns raw per-square outputs."""

    def __init__(self, ckpt=None, arch="dinos-ft-upright", device="cpu", threads=None):
        _paths()
        import torch
        from crop_models import make_net
        self.torch, self.device = torch, device
        if threads:
            torch.set_num_threads(int(threads))
        ck = ckpt or os.environ.get("IK_PIECE_CKPT") or TEAM_CKPT
        if not Path(ck).exists():
            raise FileNotFoundError(f"piece checkpoint {ck} not found (set IK_PIECE_CKPT or recogniser.ckpt)")
        self.net = make_net(arch).to(device).eval()
        self.net.load_state_dict(torch.load(ck, map_location=device))

    def raw(self, bgr, corners, f=None) -> dict:
        from data import canonical_quad, canvas_perm, warp_canvas
        from pose import focal_elev, nadir_canvas
        torch = self.torch
        h, w = bgr.shape[:2]
        c = np.asarray(corners, float)
        q, i = canonical_quad(c)
        x = (torch.from_numpy(warp_canvas(bgr, q)).permute(2, 0, 1).float()[None] / 255.0 - 0.5) / 0.25
        fl, elev = focal_elev(c, w, h, f)
        K = np.array([[fl, 0, w / 2], [0, fl, h / 2], [0, 0, 1.0]])
        with torch.no_grad():
            o = self.net(x.to(self.device), torch.from_numpy(nadir_canvas(c, K, q))[None].to(self.device)) \
                if getattr(self.net, "needs_nadir", False) else self.net(x.to(self.device))
        perm = canvas_perm(i)
        out = {"elev": np.float64(elev)}
        for k in ("type", "lum", "emb"):
            v = o[k].float().cpu().numpy()[0]
            z = np.zeros_like(v)
            z[perm] = v
            out[k] = z.astype(np.float32)
        return out


class RemoteNet:
    """The recogniser on piece_server.py (here, or on the laptop for a robot computer that cannot run it: issue #431). The frame
    goes as JPEG (quality 95, about 0.2-0.3 MB) unless jpeg=False (raw pixels, about 2 MB compressed; any server version)."""

    def __init__(self, url, timeout=30.0, jpeg=True, retries=2):
        self.url, self.timeout, self.jpeg, self.retries = url.rstrip("/"), timeout, jpeg, retries

    def raw(self, bgr, corners, f=None) -> dict:
        from .vision_remote import encode_jpeg, post
        img = {"jpg": encode_jpeg(bgr)} if self.jpeg else {"img": np.ascontiguousarray(bgr)}
        body = pack(**img, corners=np.asarray(corners, float), f=np.float64(f or 0.0))
        return unpack(post(self.url, "/raw", body, self.timeout, self.retries))


class PieceRecogniser:
    """frame (RGB, raw camera pixels) + corners -> calibrated (64, 13) posteriors."""

    def __init__(self, net, calib: dict | None = None):
        _paths()
        self.net = net
        self.calib = calib or load_calibration()
        self.last_seconds = 0.0

    @classmethod
    def from_config(cls, cfg):
        r = dict(getattr(cfg, "recogniser", None) or {})
        if r.get("kind") == "piecepose":
            from .piecepose import PiecePoseRecogniser
            return PiecePoseRecogniser.from_config(cfg)
        url = r.get("remote") or getattr(cfg, "vision_remote", None)      # recogniser.remote wins; vision_remote = every model remote (#431)
        net = RemoteNet(url) if url else LocalNet(r.get("ckpt"), r.get("arch", "dinos-ft-upright"),
                                                                      r.get("device", "cpu"), r.get("threads"))
        return cls(net, load_calibration(r["calib"]) if r.get("calib") else None)

    def raw(self, rgb, corners, f=None):
        import cv2
        t0 = time.time()
        out = self.net.raw(cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2BGR), corners, f)
        self.last_seconds = time.time() - t0
        return out

    def posterior(self, rgb, corners, f=None) -> np.ndarray:
        from core import posteriors
        raw = {k: np.asarray(v) for k, v in self.raw(rgb, corners, f).items()}
        raw["elev"] = float(raw["elev"])
        return posteriors(raw, self.calib)

    __call__ = posterior
