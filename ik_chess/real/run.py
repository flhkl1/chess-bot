"""Entry point: python ik_chess/real/run.py <command> ... (see real.cli)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.cli import main  # noqa: E402

if __name__ == "__main__":
    main()
