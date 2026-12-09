"""Shared spare-queen pool of the simul rail (layout_10ft_D.json rev 12: R{row}POOL n 0, 1 = white queens, n 2, 3 = black queens; 15 captures per board).

Refs #593 #596. Covers: Layout.spare_slot / first_free_slot (classic layouts unchanged), the scene's two spare queens per colour standing on the pool slots, a promotion CONSUMING a pool
slot, an empty pool giving a clean 'ask the human for a queen' failure plus event (not a crash), and board 1's overflow captures routing to the right end of the table.
"""
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Fail  # noqa: E402
from ik_chess.player import Player  # noqa: E402

J = json.loads((ROOT / "hardware/simul_rail/layout_10ft_D.json").read_text())
MM = 1e-3


def file_slots(board_id):
    """Pool n 0..3 of the board's row, then the board's captures n 2..16 (what the sim loader hands Layout.graveyard_slots), (x, y, station) in world metres."""
    allS = J["captured_slots"]["slots"]
    pool = sorted((s for s in allS if s["board"] == board_id[:2] + "POOL"), key=lambda s: s["n"])
    caps = sorted((s for s in allS if s["board"] == board_id), key=lambda s: s["n"])
    off = J["world_y_offset_mm"]
    return [(s["x"] * MM, (s["y"] + off) * MM, s["station_pan_x"] * MM) for s in pool + caps]


def pool_layout(board_id="R2B0"):
    b = next(b for b in J["boards"] if b["id"] == board_id)
    S = file_slots(board_id)
    L = layout_for(0.057, "ext:140,150", border=0.026, robot_white=True, piece_set="fide_c02")
    cx = b["centre_x"] * MM
    return L.with_(center=(cx, (b["centre_y"] + J["world_y_offset_mm"]) * MM), yaw_deg=180.0, robots=((cx - 0.170, 0.6096, 0.0),), arm_raise=0.062, board_thick=0.020,
                   graveyard_slots=tuple(S), graveyard_pads=tuple((x, y, 0.0225, 0.0225) for x, y, _ in S), human_keeps_captures=True, spare_per_colour=2, spare_pool=True)


def test_classic_layouts_keep_one_spare_per_colour():
    L = layout_for(0.04, "extended", two_robots=True)
    assert L.spare_per_colour == 1 and not L.spare_pool and L.first_free_slot == 1
    assert L.spare_slot(True)[0] == 1 and L.spare_slot(False)[0] == 0
    L1 = layout_for(0.04, "extended")
    assert L1.first_free_slot == 2 and L1.spare_slot(L1.robot_white[0]) == (0, 0) and L1.spare_slot(not L1.robot_white[0]) == (0, 1)
    with pytest.raises(IndexError):
        L1.spare_slot(True, 1)


def test_pool_slot_numbers_are_by_colour_and_captures_start_after_the_pool():
    L = pool_layout()
    assert [L.spare_slot(True, n)[1] for n in (0, 1)] == [0, 1] and [L.spare_slot(False, n)[1] for n in (0, 1)] == [2, 3]
    assert L.first_free_slot == 4 and len(L.graveyard_slots) == 4 + 15
    with pytest.raises(IndexError):
        L.spare_slot(True, 2)


def test_scene_stands_two_spare_queens_per_colour_on_the_pool_slots():
    from ik_chess.world import SimWorld
    L = pool_layout()
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.0)
    for white, tag in ((True, "w"), (False, "b")):
        for k in (1, 2):
            n = f"{tag}_Q_{k}"
            assert w.spare_index(n) == k - 1 and w.where[n][0] == "tray"
            slot = L.tray_slot(*L.spare_slot(white, k - 1))
            assert np.linalg.norm(w.pos(n)[:2] - slot[:2]) < 0.01, n
    assert w.spare_index("w_Q_0") is None and w.spare_index("w_P_0") is None and w.tray_next == [4]


def fake_player(where, per_colour=2, pool=None, board=""):
    ev = []
    return SimpleNamespace(w=SimpleNamespace(L=SimpleNamespace(spare_per_colour=per_colour), where=where, spare_pool=pool, board_id=board), rk=0, emit=lambda typ, arm, piece=None, sq=None, text="": ev.append((typ, text))), ev


def test_a_promotion_consumes_a_pool_slot_then_the_pool_is_empty_and_asks_the_human():
    where = {"w_Q_1": ("tray", 0, 0), "w_Q_2": ("tray", 0, 1), "b_Q_1": ("tray", 0, 2), "b_Q_2": ("tray", 0, 3)}
    p, ev = fake_player(where)
    assert Player._take_spare(p, True) == ("w_Q_1", 0)
    where["w_Q_1"] = ("sq", "a8")                                   # the promotion placed it on the board: its pool slot is free
    assert Player._take_spare(p, True) == ("w_Q_2", 1)
    assert Player._take_spare(p, False) == ("b_Q_1", 0)             # the other colour's pool is untouched
    where["w_Q_2"] = ("sq", "h8")
    with pytest.raises(Fail) as e:
        Player._take_spare(p, True)
    assert "ask the human for a queen" in str(e.value) and e.value.phase == "promotion"
    assert ev == [("spare_queen_pool_empty", "no white spare queen left in the pool: ask the human for a queen")]
    assert where["b_Q_1"][0] == "tray"                              # nothing else was touched


def test_classic_single_spare_pool_is_one_promotion_deep():
    where = {"w_Q_1": ("tray", 0, 0)}
    p, ev = fake_player(where, per_colour=1)
    assert Player._take_spare(p, True) == ("w_Q_1", 0)
    where["w_Q_1"] = ("sq", "a8")
    with pytest.raises(Fail):
        Player._take_spare(p, True)


def test_board_1_overflow_captures_route_to_the_right_end():
    for row in (1, 2):
        L = pool_layout(f"R{row}B1") if row == 2 else None
        ov = J["captured_slots"]["overflow_to_far_end"]
        S = file_slots(f"R{row}B1")
        mid = J["table"]["x1"] * MM / 2
        tail = S[4 + (ov["from_n"] - 2):]                            # pool (4) then captures n 2..: the overflow starts at n = from_n
        assert len(tail) == ov["count"] and all(x > mid and st > mid for x, _, st in tail)
        head = S[4:4 + (ov["from_n"] - 2)]
        assert all(x < mid for x, _, _ in head)
        if L is not None:
            idx = 4 + (ov["from_n"] - 2)
            assert L.slot_carriage_x(idx) > mid and abs(L.slot_carriage_x(idx) - tail[0][2]) < 1e-9     # the carriage is sent to the right end for that slot


def three_boards_share_one_row_pool():
    from ik_chess.spare_pool import SparePool
    pool = SparePool(2)
    mk = lambda b: fake_player({"w_Q_1": ("tray", 0, 0), "w_Q_2": ("tray", 0, 1), "b_Q_1": ("tray", 0, 2), "b_Q_2": ("tray", 0, 3)}, pool=pool, board=b)
    return pool, mk("R2B0"), mk("R2B1"), mk("R2B2")


def test_a_promotion_on_board_a_uses_a_slot_that_board_b_then_cannot():
    pool, (A, evA), (B, evB), (C, evC) = three_boards_share_one_row_pool()
    assert Player._take_spare(A, True) == ("w_Q_1", 0)                       # board A promotes: pool slot 0 is consumed row-wide
    assert pool.taken == {(True, 0): "R2B0"}
    assert Player._take_spare(B, True) == ("w_Q_2", 1)                       # board B's own world still has w_Q_1, but the pool slot is gone: it must take slot 1
    assert Player._take_spare(B, False) == ("b_Q_1", 0)
    with pytest.raises(Fail) as e:                                           # the third white promotion in the row finds the pool empty, on ANY board
        Player._take_spare(C, True)
    assert "ask the human for a queen" in str(e.value)
    assert evC == [("spare_queen_pool_empty", "no white spare queen left in the pool: ask the human for a queen")] and evA == [] and evB == []
    with pytest.raises(Fail):
        Player._take_spare(A, True)                                          # ... including the board that started it
    assert Player._take_spare(C, False) == ("b_Q_2", 1)                      # black has one left


def test_pool_skips_a_slot_whose_body_is_missing_in_this_world_and_never_double_books():
    from ik_chess.spare_pool import SparePool
    pool = SparePool(2)
    P, _ = fake_player({"w_Q_1": ("sq", "a8"), "w_Q_2": ("tray", 0, 1)}, pool=pool, board="R1B0")     # this world already promoted its first queen to the board
    assert Player._take_spare(P, True) == ("w_Q_2", 1) and pool.taken == {(True, 1): "R1B0"}
    assert pool.free(True) == [0] and pool.free(False) == [0, 1]
