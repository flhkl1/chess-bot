import json
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "pieces" / "reader2"))
import failure_gallery as G


def test_modes():
    assert G.mode_of(1, 7) == "side_flip" and G.mode_of(1, 3) == "pawn_to_bishop" and G.mode_of(5, 6) == "qkb_mixup"
    assert G.mode_of(10, 12) == "dark_to_king" and G.mode_of(2, 0) == "piece_read_empty" and G.mode_of(0, 4) == "empty_read_piece"
    assert G.mode_of(4, 2) == "other_type"


def test_gallery_end_to_end(tmp_path):
    rng = np.random.default_rng(0)
    im = np.full((480, 640, 3), 120, np.uint8)
    cv2.imwrite(str(tmp_path / "b.jpg"), im)
    corners = [[100, 420], [540, 420], [520, 60], [120, 60]]
    y = np.zeros(64, int); y[8:16] = 1; y[48:56] = 7; y[3] = 5; y[60] = 12; y[5] = -1
    items = [{"id": "b1", "path": str(tmp_path / "b.jpg"), "corners": corners, "y": y.tolist(), "src": "t"}]
    json.dump(items, open(tmp_path / "items.json", "w"))
    lg = np.full((1, 64, 13), -8.0)
    for k in range(64):
        lg[0, k, max(y[k], 0)] = 8.0
    lg[0, 9, :] = -8; lg[0, 9, 3] = 8      # pawn -> bishop
    lg[0, 10, :] = -8; lg[0, 10, 7] = 8    # pawn colour flip
    lg[0, 3, :] = -8; lg[0, 3, 6] = 8      # queen -> king
    lg[0, 20, :] = -8; lg[0, 20, 2] = 8    # empty -> knight
    lg[0, 5, :] = -8; lg[0, 5, 9] = 8      # hidden square: must be skipped
    np.savez(tmp_path / "e.npz", logits=lg)
    json.dump([{"id": "b1"}], open(tmp_path / "e.meta.json", "w"))
    out = tmp_path / "gal"
    r = G.build([f"t={tmp_path / 'e'}:{tmp_path / 'items.json'}"], str(out))
    assert r["errors"] == 4 and r["squares"] == 63
    modes = {m["mode"]: m["errors"] for m in r["modes"]}
    assert modes["pawn_to_bishop"] == 1 and modes["side_flip"] == 1 and modes["qkb_mixup"] == 1 and modes["empty_read_piece"] == 1
    assert sum(modes.values()) == 4
    assert (out / "00_overview.png").exists() and len(list(out.glob("0[1-9]_*.png"))) == 4
    # feh reads captions named <image file name INCLUDING the extension>.txt (a caption named without it is silently ignored)
    for png in out.glob("*.png"):
        assert (out / "captions" / (png.name + ".txt")).exists(), png.name
    q = [json.loads(l) for l in open(out / "review_queue.jsonl")]
    assert len(q) == 4 and all(0 <= e["sq"] < 64 and 0 <= e["reader"] <= 12 for e in q)
