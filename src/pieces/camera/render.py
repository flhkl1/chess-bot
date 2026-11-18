"""Exact-silhouette occlusion renderer: per-piece alone masks, painter order by horizontal distance (pieces are disjoint).

visible fraction = |alone mask minus the masks of nearer pieces| / |alone mask|. Head = top 35% of the piece, base band =
lowest 18%; both are measured against OTHER pieces only (self-occlusion is not an occlusion by a neighbour).
"""
import json
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
import trimesh

from geom import BOARD_TOP, CELL, Cam, cell_xy

REPO_DATA = Path("/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/data/pieces/meshes/lib_staunton")
PIECES_JSON = Path("/home/andrew/berkeley/cs180/final_project/chess-bot/third_party/vla-chess/assets/chess/pieces.json")
NAMES = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}
SCALE = 0.5            # mask resolution relative to 1280x720
HEAD_FRAC, BASE_FRAC = 0.35, 0.18


@lru_cache(None)
def _meshes():
    idx = {x["id"]: x for x in json.load(open(REPO_DATA / "index.json"))}
    spec = json.load(open(PIECES_JSON))
    out = {}
    for t, nm in NAMES.items():
        m = trimesh.load(REPO_DATA / f"polyhaven_staunton_{t}0.obj", force="mesh")
        rb_mesh = idx[f"polyhaven_staunton_{t}0"]["base_radius"]
        V = np.asarray(m.vertices, float).copy()
        # Kripner's measured height and base radius for this piece type; mesh height is normalised to 1
        V[:, :2] *= spec[nm]["base_radius"] * 1000 / rb_mesh
        h = spec[nm]["height"] * 1000
        V[:, 2] *= h
        out[t] = (V, np.asarray(m.faces), h)
    return out


def build_scene(pieces, king_mm=63.0):
    """pieces: list of (letter, f, r) with letter KQRBNP upper = white. Returns per-piece world vertices, faces, meta."""
    M = _meshes()
    s = king_mm / 63.0
    items = []
    for ch, f, r in pieces:
        V, Fc, h = M[ch.upper()]
        V = V * s
        if ch.upper() == "N":   # knights face the opponent (mesh faces +y; white faces -y toward the arm side = black)
            if ch.isupper():
                V = V * [-1, -1, 1]
        x, y = cell_xy(f, r)
        W = V + [x, y, BOARD_TOP]
        z = V[Fc, 2].mean(1) / (h * s)
        items.append(dict(ch=ch, f=f, r=r, V=W, F=Fc, zrel=z, xy=(x, y), h=h * s))
    return items


def _mask(P2, F, sel, shape):
    img = np.zeros(shape, np.uint8)
    tri = np.round(P2[F[sel]] * 16).astype(np.int32)    # 4 bit subpixel
    cv2.fillPoly(img, list(tri), 1, lineType=cv2.LINE_8, shift=4)
    return img


def occlusion(items, cam, K, w=1280, h=720, extra_cover=None):
    """Per piece: dict(vis, head, base, area, head_area, base_area) as fractions/pixel counts."""
    shape = (int(h * SCALE), int(w * SCALE))
    Ks = K.copy()
    Ks[:2] *= SCALE
    gx, gy = cam.C[0], cam.C[1]
    order = sorted(range(len(items)), key=lambda i: np.hypot(items[i]["xy"][0] - gx, items[i]["xy"][1] - gy))
    cover = np.zeros(shape, np.uint8) if extra_cover is None else extra_cover.copy()
    res = [None] * len(items)
    for i in order:
        it = items[i]
        P2, _ = cam.proj(it["V"], Ks)
        full = _mask(P2, it["F"], slice(None), shape)
        head = _mask(P2, it["F"], it["zrel"] > 1 - HEAD_FRAC, shape)
        base = _mask(P2, it["F"], it["zrel"] < BASE_FRAC, shape)
        free = cover == 0
        a, ha, ba = int(full.sum()), int(head.sum()), int(base.sum())
        res[i] = dict(ch=it["ch"], f=it["f"], r=it["r"], area=a, head_area=ha, base_area=ba,
                      vis=int((full & free).sum()) / max(a, 1), head=int((head & free).sum()) / max(ha, 1),
                      base=int((base & free).sum()) / max(ba, 1), mask=full)
        cover |= full
    return res
