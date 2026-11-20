"""play_game.py argument handling (issue #112/#128): --scan-robot through the REAL argparse and main() setup path (a unit test of the resolver alone missed an eager int('white')).
Needs MuJoCo (osmesa), about 3 GB: run through dibs."""
import sys
from pathlib import Path
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import play_game  # noqa: E402

PGN = str(Path(__file__).resolve().parents[1] / "games" / "alphazero_stockfish8_2017_immortal_zugzwang.pgn")


class FakePl:
    def robot_for(self, white):
        return 1 if white else 0


@pytest.mark.parametrize("spec,want", [(None, None), ("white", 1), ("black", 0), ("1", 1), ("0", 0)])
def test_resolver(spec, want):
    assert play_game.resolve_scan_robot(spec, FakePl()) == want


def test_main_setup_path_accepts_white_black_and_index():
    got = {}
    for spec in ("white", "black", "1"):
        pl = play_game.main(["--pgn", PGN, "--out-prefix", "/nonexistent/x", "--mode", "wrist", "--boardscan", "--scan-every", "2", "--scan-robot", spec, "--setup-only"])
        got[spec] = pl.scan_robot
        assert pl.scan_policy is not None and pl.scan is not None
    assert got["white"] == 1 and got["black"] == 0 and got["1"] == 1
