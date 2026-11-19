import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "ikteach"))
from export_lerobot import instruction, resample  # noqa: E402


def test_resample_endpoints_and_length():
    a = np.arange(10, dtype=np.float32)[:, None] * np.ones((1, 6), np.float32)
    r = resample(a, 0.08, 30)
    assert abs(r[0, 0]) < 1e-6 and abs(r[-1, 0] - 9) < 0.5
    assert abs(len(r) - (9 * 0.08 * 30 + 1)) <= 1
    assert np.all(np.diff(r[:, 0]) >= 0)


def test_instruction_variants():
    ev = [{"type": "ply_start", "text": "g1f3"}]
    assert instruction({"kind": "normal", "san": "Nf3"}, ev, "N") == "Move the knight from g1 to f3"
    assert instruction({"kind": "capture", "san": "Nxe5"}, [{"type": "ply_start", "text": "f3e5"}], "N").startswith("Capture on e5")
    assert instruction({"kind": "castle", "san": "O-O-O"}, ev, "K") == "Castle queenside"
    assert instruction({"kind": "castle", "san": "O-O"}, ev, "K") == "Castle kingside"
    assert "promote to a queen" in instruction({"kind": "normal", "san": "e8=Q"}, [{"type": "ply_start", "text": "e7e8"}], "P")
