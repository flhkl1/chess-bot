"""Dry run of the held-out rig flow on a fake 3-photo session in the #400 E format (fens.txt line: `name.jpg <FEN> <white side>`)."""
import argparse
import json
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rig_heldout as rh  # noqa: E402

FENS = """robotset_001.jpg rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR bottom
robotset_002.jpg 8/8/3Q4/8/8/8/8/8 bottom
robotset_003.jpg QQQQQQQQ/PPPPPPPP/8/8/8/8/8/pppppppp left
"""
CORNERS = "10,300;300,300;300,10;10,10"


def ns(**k):
    return argparse.Namespace(**k)


@pytest.fixture
def session(tmp_path):
    for n in (1, 2, 3):
        cv2.imwrite(str(tmp_path / f"robotset_00{n}.jpg"), np.full((320, 320, 3), 90 + n, np.uint8))
    (tmp_path / "fens.txt").write_text(FENS)
    return tmp_path


def ingest(d, out, **kw):
    a = dict(dir=str(d), corners=CORNERS, set="s1", board="folding", lamp="dim", lux=20.0, day="20261203", camera="overhead", label_source="typed_fen_unconfirmed", out=str(out))
    a.update(kw)
    rh.cmd_ingest(ns(**a))
    return json.load(open(out))


def test_fen_to_y_illegal_positions_allowed():
    y = rh.fen_to_y("QQQQQQQQ/PPPPPPPP/8/8/8/8/8/pppppppp")
    assert y[56] == 5 and y[48] == 1 and y[0] == 7 and sum(v > 0 for v in y) == 24
    with pytest.raises(ValueError):
        rh.fen_to_y("8/8/8")


def test_ingest_split_queue(session, tmp_path):
    items = ingest(session, tmp_path / "items.json")
    assert len(items) == 3 and items[0]["video"] == "s1|folding|dim|20261203" and items[1]["y"][43] == 5  # d6 = rank 6 file d = 5*8+3
    assert all(it["label_source"] == "typed_fen_unconfirmed" and os.path.exists(it["path"]) for it in items)
    rh.cmd_split(ns(items=str(tmp_path / "items.json"), known=None, out=str(tmp_path / "split.json")))
    sp = json.load(open(tmp_path / "split.json"))
    assert {x["split"] for x in sp} == {"gate"}  # one set: everything held out
    rh.cmd_queue(ns(items=str(tmp_path / "split.json"), out=str(tmp_path / "q.jsonl")))
    q = [json.loads(line) for line in open(tmp_path / "q.jsonl")]
    assert len(q) == 3 and len(q[0]["labels"]) == 64 and q[0]["labels"] == items[0]["y"] and "no accept_all" in q[0]["note"]


def test_split_by_set_is_deterministic_and_whole_sets():
    a = rh.split_sets(["a", "b", "c", "d", "a"])
    assert a == rh.split_sets(["d", "c", "b", "a"]) and sorted(a.values()) == ["gate", "gate", "train", "train"]
    assert rh.split_sets(["only"]) == {"only": "gate"}
