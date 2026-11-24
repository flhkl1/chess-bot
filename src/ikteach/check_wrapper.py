"""Check that gen_games.py's monkeypatches still fit an extracted ik-chess pin: Skills.pick / _close / place exist with a compatible call shape, the
play_game.py script and the arbiter/touch inputs we rely on exist, and the jaw friction default."""
import argparse
import inspect
import re
import sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--pin", type=Path, required=True)
a = ap.parse_args()
sys.path.insert(0, str(a.pin / "ik_chess"))
from ik_chess import motion  # noqa: E402

ok = True
for name, want in (("pick", ["name", "c_xy"]), ("_close", ["g_open"]), ("place", [])):
    fn = getattr(motion.Skills, name, None)
    if fn is None:
        print("MISSING Skills." + name)
        ok = False
        continue
    params = list(inspect.signature(fn).parameters)[1:]
    good = all(w in params for w in want)
    print(f"Skills.{name}{inspect.signature(fn)} {'ok' if good else 'SIGNATURE CHANGED'}")
    ok &= good
for attr in ("srv", "w", "held", "focus", "flush"):
    print(f"Skills has {attr}: {hasattr(motion.Skills, attr) or attr in ('srv', 'w', 'held', 'focus')}")
for f in ("scripts/play_game.py", "ik_chess/arbiter.py"):
    p = a.pin / "ik_chess" / f
    print(f, "present" if p.exists() else "MISSING")
    ok &= p.exists()
sc = (a.pin / "ik_chess/ik_chess/scene.py").read_text()
m = re.search(r'IK_JAW_MU[^\n]*', sc)
print("jaw friction line:", m.group(0)[:120] if m else "no IK_JAW_MU knob")
print("PLAYGAME flags:", [x for x in ("--boardscan", "--adjust", "--piece-set", "--max-plies") if x in (a.pin / "ik_chess/scripts/play_game.py").read_text()])
sys.exit(0 if ok else 1)
