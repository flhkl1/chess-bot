"""Load a layout JSON and optionally lower the whole stack to a different base height (the strut is the adjustable part:
all z above the cross-bars shift down by the same amount). base_mm = base height above the table, e.g. 82.6."""
import json
from pathlib import Path


def load(path, base_mm=None):
    J = json.loads(Path(path).read_text())
    if base_mm is None:
        return J
    dz = J["heights_z"]["base_height_above_table"] - base_mm
    H = J["heights_z"]
    for k in list(H):
        if k not in ("table_top",):
            H[k] = H[k] - dz
    H["base_height_above_table"] = base_mm
    for c in J["cross_bars"]:
        c["z1"] -= dz
    for k in ("z0", "z1"):
        J["beam"][k] -= dz; J["rails"][k] -= dz
    J["carriage"]["plate_z"] = [z - dz for z in J["carriage"]["plate_z"]]
    J["carriage"]["belt_z"] -= dz
    d = J["drag_chain"]
    if "shelf" in d:
        d["shelf"]["z_top"] -= dz
        d["lane_fixed_z"] = [z - dz for z in d["lane_fixed_z"]]; d["lane_moving_z"] = [z - dz for z in d["lane_moving_z"]]; d["loop_top_z"] -= dz
    for c in J["clocks"]:
        c["z0"] -= dz
    return J
