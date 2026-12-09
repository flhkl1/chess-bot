"""Check the constants the carriage sheets (B1, B2, C, D) draw against the canonical geometry file (layout_10ft_D.json).
Run: python3 check_geometry.py [path/to/layout_10ft_D.json]   (default: hardware/simul_rail/layout_10ft_D.json in the repo, else $LAYOUT).
Exits 1 and prints every mismatch.  The sheets' labels are generated from the file's rev (common.GEOM_REV); the guide's markers are checked by stamp_rev.py --check."""
import json, os, sys
from common import *
HERE = os.path.dirname(os.path.abspath(__file__))
cands = [sys.argv[1] if len(sys.argv) > 1 else "", os.environ.get("LAYOUT", ""), os.path.join(HERE, "..", "..", "..", "hardware", "simul_rail", "layout_10ft_D.json")]
path = next(p for p in cands if p and os.path.exists(p))
L = json.load(open(path)); P = L["platform"]; T = L["travel"]
bad = []
def eq(name, a, b, tol=1e-6):
    ok = all(abs(x - y) <= tol for x, y in zip(a, b)) if isinstance(a, (tuple, list)) else abs(a - b) <= tol
    if not ok: bad.append("%s: sheets %s, file %s" % (name, a, b))
if L["rev"] != GEOM_REV: bad.append("file rev %s, sheet labels say %s (set LAYOUT to the same file)" % (L["rev"], GEOM_REV))
import stamp_rev
bad += stamp_rev.problems()
eq("truck_x", TRUCK_XS, tuple(P["truck_x"]))
eq("plank x", (-227.0, -227.0 + PLANK_L), (P["plank"]["x0"], P["plank"]["x1"]))
eq("plank width", PLANK_W, P["plank"]["y1"] - P["plank"]["y0"])
eq("travel (platform centre)", (LIM_LO, LIM_HI), tuple(T["platform_centre_x"]))
eq("pan axis offset", PAN_OFF, P["pan_axis_offset"])
eq("tube y", TUBE_Y, L["rail"]["tubes_y"][1])
eq("top length", TOP_L, L["rail"]["tube_x1"])
eq("belt z", BELT_Z, P["belt_z_above_table"])
eq("belt anchor post top (z)", ANCHOR_TOP, P["belt_anchor_posts"]["z"][1])
eq("boards near edge", NEAR, -L["boards"][0]["y_near"])
eq("board centres (the file, not S7)", (586.0, 1224.0, 1862.0, 2500.0), tuple(b["centre_x"] for b in L["boards"][:4]))
eq("servo axis", (158.0, -5.1), tuple(P["servo_cradle"]["servo_axis"]))
eq("cradle x", (128.0, 188.0), (P["servo_cradle"]["x0"], P["servo_cradle"]["x1"]))
eq("idlers", (126.0, 190.0), tuple(i["x"] for i in P["idlers"]))
eq("pi box x", (-258.7, -202.7), (P["mast"]["pi_box"]["x0"], P["mast"]["pi_box"]["x1"]))
eq("pi box z", (75.0, 181.0), (P["mast"]["pi_box"]["z0"], P["mast"]["pi_box"]["z1"]))
eq("mast post x", -190.0, P["mast"]["post_x"])
eq("camera head z", (697.0, 703.0), (P["mast"]["camera_head"]["z0"], P["mast"]["camera_head"]["z1"]))
eq("top above table", 62.0, P["top_above_table"])
eq("belt anchor x", (15.0, 3033.0), tuple(P["belt_anchor_x"]))
eq("keep-out radius", 79.6, P["keepout_radius_about_pan_axis"])
print("checked against %s (rev %s): %s" % (os.path.abspath(path), L["rev"], "OK" if not bad else "%d MISMATCH(ES)" % len(bad)))
for b in bad: print("  " + b)
sys.exit(1 if bad else 0)
