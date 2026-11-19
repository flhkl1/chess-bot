"""Static castling margin vs king height: the FIDE-proportioned set at a 57 mm board with the king scaled (height and base/crown together) from 85 to 146 mm;
for each, the planner's best rook grasp next to the castled king (O-O and O-O-O, both arms).   python piece_sets_king_sweep.py"""
import copy, json, sys
from pathlib import Path
sys.argv = [sys.argv[0], "fide_c02"]
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
src = open(Path(__file__).parent / "piece_sets_test.py").read().split("L = layout()")[0]
exec(src)
from ik_chess import piece_sets as ps
from ik_chess.geometry import PIECE_SETS
try:
    from ik_chess.geometry import SET_KING_HEIGHT
except ImportError:
    SET_KING_HEIGHT = {}       # planner commit before the king-height cap
out = []
for kh in (85, 95, 105, 116, 126, 136, 146):
    nm = f"fide_k{kh}"
    sp = copy.deepcopy(ps.SPECS["fide_c02"])
    f = kh / 95.0
    sp["pieces"]["K"]["h"] = kh
    sp["pieces"]["K"]["base"] = sp["pieces"]["K"]["base"] * f
    sp["square_mm"] = 57.0
    ps.SPECS[nm] = sp
    PIECE_SETS[nm] = ps.profiles_native(nm)
    SET_KING_HEIGHT[nm] = kh * 1e-3
    name = nm
    L = ps.layout_for_set(nm)
    for key in ("G17_W_O-O", "G17_B_O-O", "X_W_O-O-O", "X_B_O-O-O"):
        g = rook_grasp(L, key, 7)
        out.append(dict(king_mm=kh, case=key, **g))
        print(out[-1], flush=True)
res = Path(__file__).resolve().parents[2] / "results" / "piece_sets"
json.dump(out, open(res / "king_sweep.json", "w"), indent=1, default=float)
