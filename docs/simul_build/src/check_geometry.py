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
eq("plank x", (PLANK_X0, PLANK_X0 + PLANK_L), (P["plank"]["x0"], P["plank"]["x1"]))
eq("plank width", PLANK_W, P["plank"]["y1"] - P["plank"]["y0"])
eq("travel (platform centre)", (LIM_LO, LIM_HI), tuple(T["platform_centre_x"]))
eq("pan axis offset", PAN_OFF, P["pan_axis_offset"])
eq("tube y", TUBE_Y, L["rail"]["tubes_y"][1]); eq("top length", TOP_L, L["rail"]["tube_x1"])
eq("belt z", BELT_Z, P["belt_z_above_table"]); eq("belt anchor post top (z)", ANCHOR_TOP, P["belt_anchor_posts"]["z"][1])
eq("boards near edge", NEAR, -L["boards"][0]["y_near"]); eq("board centres", tuple(BOARD_C), tuple(b["centre_x"] for b in L["boards"][:4]))
eq("servo axis", SERVO_AXIS, tuple(P["servo_cradle"]["servo_axis"])); eq("cradle x", CRADLE_X, (P["servo_cradle"]["x0"], P["servo_cradle"]["x1"]))
eq("idlers", IDLER_X, tuple(i["x"] for i in P["idlers"])); eq("pi box x", (PI_BOX["x0"], PI_BOX["x1"]), (P["mast"]["pi_box"]["x0"], P["mast"]["pi_box"]["x1"]))
eq("mast post x", MAST_X, P["mast"]["post_x"]); eq("camera head z", (HEAD["z0"], HEAD["z1"]), (P["mast"]["camera_head"]["z0"], P["mast"]["camera_head"]["z1"]))
eq("top above table", TOP_Z, P["top_above_table"]); eq("belt anchor x", BELT_ANCHOR_X, tuple(P["belt_anchor_x"])); eq("keep-out radius", KEEPOUT_R, P["keepout_radius_about_pan_axis"])
# the sheets must DRAW these from the file: no hand-typed copy of a file-held value in the sheet code (numbers in prose strings are not code; they are listed in the PR body)
import ast
HELD = {}
for k, v in (("truck_x[0]", P["truck_x"][0]), ("truck_x[1]", P["truck_x"][1]), ("servo axis x", P["servo_cradle"]["servo_axis"][0]), ("servo axis y", P["servo_cradle"]["servo_axis"][1]),
             ("idler x0", P["idlers"][0]["x"]), ("idler x1", P["idlers"][1]["x"]), ("pi box x0", P["mast"]["pi_box"]["x0"]), ("pi box x1", P["mast"]["pi_box"]["x1"]),
             ("camera head z0", P["mast"]["camera_head"]["z0"]), ("camera head z1", P["mast"]["camera_head"]["z1"]), ("cradle x0", P["servo_cradle"]["x0"]), ("cradle x1", P["servo_cradle"]["x1"]),
             ("mast x", P["mast"]["post_x"]), ("lug front x", P["lugs"]["front"]["x"])):
    HELD.setdefault(abs(float(v)), k)
for f in ("fig_b.py", "fig_b2.py", "fig_c.py", "fig_d.py"):
    for n in ast.walk(ast.parse(open(os.path.join(HERE, f)).read())):
        if isinstance(n, ast.Constant) and isinstance(n.value, (int, float)) and not isinstance(n.value, bool) and abs(float(n.value)) in HELD:
            bad.append("%s line %d: hand-typed %s (= file %s): use the common.py constant" % (f, n.lineno, n.value, HELD[abs(float(n.value))]))
print("checked against %s (rev %s): %s" % (os.path.abspath(path), L["rev"], "OK" if not bad else "%d MISMATCH(ES)" % len(bad)))
for b in bad: print("  " + b)
sys.exit(1 if bad else 0)
