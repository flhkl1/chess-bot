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


def test_main_setup_path_accepts_scan_robot_white():
    """The crash (eager int('white')) was in main()'s own setup path. One world only (each one costs about 1 GB); black and the index go through the same resolver, tested above."""
    pl = play_game.main(["--pgn", PGN, "--out-prefix", "/nonexistent/x", "--mode", "wrist", "--boardscan", "--scan-every", "2", "--scan-robot", "white", "--setup-only"])
    assert pl.scan_robot == pl.robot_for(True)
    assert pl.scan_policy is not None and pl.scan is not None
