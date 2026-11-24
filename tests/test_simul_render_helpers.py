"""Cheap guards for the simul-rail render scripts (tools/simul_render): no Blender, no MuJoCo.
 * every real-game position in games.py yields a legal move (the render plans exactly that move);
 * rigjson.load(base_mm=...) lowers the whole stack above the cross-bars by one amount and leaves the table alone;
 * the layout JSONs the scene builders read carry the keys they use (clocks per board, carriage stops / plate, heights);
 * make_cfg builds still / animation configs for R, B and lean B-wood (stops, board sims, shots, schedule keys)."""
import json
import os
import sys
from pathlib import Path

import chess
import pytest

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools" / "simul_render"
JSONS = ROOT / "hardware" / "simul_rail"
sys.path.insert(0, str(TOOLS))


def _need(p):
    if not p.exists():
        pytest.skip(f"{p.name} not in this checkout")


def test_game_positions_have_legal_moves():
    import games
    for table in (games.PLAN, games.PLAN2):
        for g, p in table:
            fen, uci, san = games.position(g, p)
            b = chess.Board(fen)
            assert chess.Move.from_uci(uci) in b.legal_moves, (g, p, uci)


def test_rigjson_lowers_stack_uniformly():
    import rigjson
    f = JSONS / "layout_R_one_row.json"
    _need(f)
    J0, J1 = rigjson.load(f), rigjson.load(f, base_mm=82.6)
    dz = J0["heights_z"]["base_height_above_table"] - 82.6
    assert dz > 0
    assert J1["heights_z"]["base_height_above_table"] == pytest.approx(82.6)
    assert J1["heights_z"]["table_top"] == J0["heights_z"]["table_top"]
    assert J1["beam"]["z0"] == pytest.approx(J0["beam"]["z0"] - dz)
    assert J1["beam"]["z1"] - J1["beam"]["z0"] == pytest.approx(J0["beam"]["z1"] - J0["beam"]["z0"])    # the beam keeps its height
    assert J1["carriage"]["plate_z"][1] == pytest.approx(J0["carriage"]["plate_z"][1] - dz)
    assert J1["clocks"][0]["z0"] == pytest.approx(J0["clocks"][0]["z0"] - dz)


@pytest.mark.parametrize("name", ["layout_R_one_row.json", "layout_B_two_rows.json", "layout_Bminus_two_rows_one_rail.json"])
def test_layout_json_keys_used_by_the_scene(name):
    f = JSONS / name
    _need(f)
    J = json.loads(f.read_text())
    for k in ("tables", "boards", "carriage_stops", "cross_bars", "beam", "rails", "carriage", "drag_chain", "clocks", "heights_z"):
        assert k in J, k
    assert len(J["boards"]) == len(J["clocks"]) >= 8
    for c in J["clocks"]:
        assert len(c["size_mm"]) == 3 and "robot_button_xy" in c and "z0" in c
    assert all("x" in s and "y" in s for s in J["carriage_stops"])


def test_make_cfg_builds_for_every_variant():
    _need(JSONS / "layout_R_one_row.json")
    _need(JSONS / "layout_Bwood_lean.json")
    os.environ.setdefault("SIMUL_RENDER_OUT", "/tmp/simul_render_test")
    import make_cfg as m
    for var in ("R", "B", "Bminus"):
        c = m.make("still", var, "hero", "/tmp/x.png")
        assert len(c["boards"]) == 8 and c["variant"] == var and "hero" in c["shots"]
    a = m.anim_cfg("R", [(0, "R_p0", 0, 1.0), (2, "R_p2", 2, 1.0)], "/tmp/y_", frames=[1, 10])
    assert [p["board"] for p in a["plies"]] == [0, 2] and a["boards"][0]["sim"] == "R_p0" and a["boards"][1]["sim"] == "R_t1"
    lean = m.lean_anim_cfg([(0, "BwL_H_0", 103.0), (4, "BwL_B_1", 209.0)], "/tmp/z_", total=40.0)
    assert lean["variant"] == "BwoodLean" and lean["plies"][1]["x_mm"] == 209.0 and {"wide", "follow", "wheels"} <= set(lean["shots"])
