"""Back to the hand-guided board model (main 2026-12-05 23:3x: the wrist-camera correction moved the model +10.5 mm x / +5.5 mm y, and
the jaws landed that way, between e5 and d5). The cameras stay fixed to the board: T_rc_new = T_rb(hand-guided) @ inv(T_rb(current)) @ T_rc."""
import json, shutil, numpy as np
from pathlib import Path
cur_p, hg_p, ex_p = Path("calib/board_model_long.json"), Path("calib/board_model_long.json.bak"), Path("calib/extrinsics_long.json")
cur, hg = json.loads(cur_p.read_text()), json.loads(hg_p.read_text())
print("current:", cur.get("method"), "| .bak:", hg.get("method"))
assert "hand_guided" in str(hg.get("method", "")), "the .bak is not the hand-guided fit: stop"
def T(m):
    t = np.eye(4); t[:3, :3] = np.c_[np.array(m["files_dir"]), np.array(m["ranks_dir"]), np.array(m["normal"])]; t[:3, 3] = m["origin_mm"]; return t
Tc, Th = T(cur), T(hg)
for m, name in ((cur, "current"), (hg, "hand-guided")):
    sq = float(m["square_mm"]); e5 = np.array(m["origin_mm"]) + 4.5 * sq * np.array(m["files_dir"]) + 4.5 * sq * np.array(m["ranks_dir"])
    print(f"  e5 centre in the arm frame, {name}: ({e5[0]:.1f}, {e5[1]:.1f}, {e5[2]:.1f}) mm")
shutil.copy(cur_p, "calib/main42/board_model_long.wristcorr.json"); shutil.copy(ex_p, "calib/main42/extrinsics_long.wristcorr.json")
ex = json.loads(ex_p.read_text())
for c in ex:
    c["T_rc"] = (Th @ np.linalg.inv(Tc) @ np.array(c["T_rc"])).tolist()
    c["note"] = str(c.get("note", "")) + "; moved with the board model back to the hand-guided fit (main 23:3x)"
ex_p.write_text(json.dumps(ex, indent=1) + "\n"); cur_p.write_text(hg_p.read_text())
print("board model = hand-guided fit; extrinsics moved with it (old: calib/main42/*.wristcorr.json)")
