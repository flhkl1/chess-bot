"""play_loop.py with per-stage spans (trace_spans.py): the same game, the same arguments, nothing in play_loop.py changed.

  CL_MAIN=traced_play_loop.py ./cl.sh play ...    (instead of CL_MAIN=play_loop.py; every argument stays as it was)

Installs the tracer (it wraps the loop's, the runner's and the planner's functions by name and tees stdout), then runs
play_loop.py as __main__ (runpy) with this process's argv, argv[0] being play_loop.py's own path as when it is run directly.
Spans go to ~/Desktop/chess/run_logs/trace/<time>_<--out name>.jsonl; the panel's Observe tab shows them (Pipeline).
TRACE=0 in the environment runs the game untraced through this same launcher."""
import os
import runpy
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
PLAY = HERE / "play_loop.py"

if __name__ == "__main__":
    sys.argv[0] = str(PLAY)
    if str(HERE) not in sys.path:
        sys.path.insert(0, str(HERE))
    if os.environ.get("TRACE", "1") != "0":
        try:
            import trace_spans
            trace_spans.install(sys.argv)
        except Exception as e:  # noqa: BLE001  (the game runs untraced rather than not at all)
            print(f"trace: install failed ({type(e).__name__}: {e}): the game runs untraced", flush=True)
    runpy.run_path(str(PLAY), run_name="__main__")
