"""Thin launcher of ik_chess/real/exec_sim.py (the executed-path clearance experiment, #597): python scripts/long_arm/fastgrasp_exec_clear.py --workers 6 --out OUT.jsonl"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ik_chess"))
from real.exec_sim import main  # noqa: E402

main()
