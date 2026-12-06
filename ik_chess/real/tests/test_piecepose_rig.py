"""PiecePose through the runner's interfaces on the REAL nov21 rig frames (runs/*/overhead.jpg, labels checked by eye in
src/pieces/yolo/canon/rig_nov21.py): the calibrated corners, the recogniser's (64, 13) probabilities and the board
reader. These frames were looked at while PiecePose was built (development data, not a test). Skipped if the frames or
the weights are not on this machine (IK_PIECEPOSE_WEIGHTS)."""
import glob
import os
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
from real import piecepose as PP  # noqa: E402
from real.config import Config  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
W = Path(os.environ.get("IK_PIECEPOSE_WEIGHTS", PP.WEIGHTS))
RUNS = sorted(glob.glob(str(ROOT / "runs" / "*" / "overhead.jpg")))
pytestmark = pytest.mark.skipif(not W.exists() or not RUNS, reason="nov21 frames / PiecePose weights missing")
LETTER13 = "-PNBRQKpnbrqk"


def labelled():
    sys.path.insert(0, str(ROOT / "src" / "pieces" / "yolo" / "canon"))
    from rig_nov21 import LABELS, SKIPPED
    out = []
    for f in RUNS:
        run = Path(f).parent.name
        lab = LABELS.get(run[-6:])
        if lab is not None and run[-6:] not in SKIPPED:
            out.append((f, lab))
    return out


@pytest.fixture(scope="module")
def rig():
    cfg = Config(board_model=str(ROOT / "calib" / "board_model.json"), extrinsics_overhead=str(ROOT / "calib" / "extrinsics_overhead.json"),
                 arm="stock", robot_color="black")
    pp = PP.PiecePose(W, device=os.environ.get("IK_PIECEPOSE_DEVICE", "cpu"))
    return SimpleNamespace(cfg=cfg, rd=PP.PiecePoseReader(cfg, grab=None, pp=pp), rec=PP.PiecePoseRecogniser(pp, PP._overhead(cfg).f))


def test_rig_frames_through_the_recogniser_and_the_reader(rig):
    items = labelled()
    assert len(items) >= 25
    right = wrong = missed = false = rec_right = flagged = 0
    off, slow = [], []
    for f, lab in items:
        bgr = cv2.imread(f)
        post = rig.rec(bgr[..., ::-1], rig.rd.corners_px())
        seen = rig.rd.read(bgr)
        slow.append(rig.rec.last_seconds)
        for sq, t in lab.items():
            s = (int(sq[1]) - 1) * 8 + "abcdefgh".index(sq[0])
            got = seen.get(sq)
            if got is None:
                missed += 1
                continue
            if t == "?":
                continue
            flagged += got["pose"] != "standing" or got["unsure"]
            ok = got["letter"] == t and rig.rd.white(got)
            right, wrong = right + ok, wrong + (not ok)
            rec_right += LETTER13[post[s].argmax()] == t
            off.append(np.hypot(*got["offset_mm"]))
        false += sum(1 for sq in seen if sq not in lab)
    n = right + wrong + missed
    print(f"\nnov21 overhead, {len(items)} frames: reader right {right}/{n}, wrong {wrong}, missed {missed}, false {false}; "
          f"recogniser argmax right {rec_right}; standing pieces read lying or unsure {flagged}; offset from the square centre median {np.median(off):.1f} mm; "
          f"model {np.median(slow) * 1000:.0f} ms/frame")
    assert right / n >= 0.9 and false <= len(items) // 5
