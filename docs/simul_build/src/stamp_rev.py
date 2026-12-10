"""One source for every revision label (audit 3 S6).  The geometry rev comes from layout_10ft_D.json ("rev"); the carriage rev from common.CARRIAGE_REV.
The guide writes them as rev <!--G-->N<!--/G--> and rev <!--C-->X<!--/C--> (also <!--H--> = min HFOV from the file, <!--I5-->/<!--I4--> = insert counts from parts_check_rev3.json); this script rewrites the values.  python3 stamp_rev.py [--check] [layout.json]
--check: exit 1 if a marker is stale OR the guide carries an unmarked 'file rev N' / 'geometry rev N' / 'layout_10ft_D.json ... rev N' (history is written 'since rev N' / 'in rev N')."""
import re, sys, json, os
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from common import GEOM_REV, CARRIAGE_REV, layout_path
GUIDE = os.path.join(HERE, "..", "..", "SIMUL_BUILD_GUIDE.md")
BARE = re.compile(r"(?:file rev|geometry rev|geometry file rev|layout_10ft_D\.json\)? \*{0,2}\(?rev) \d+")
L = json.load(open(layout_path()))
PARTS = os.path.join(HERE, "..", "..", "..", "hardware", "simul_rail", "stl_d", "parts_check_rev3.json")
IC = json.load(open(PARTS))["insert_counts"]
VALUES = {"G": GEOM_REV, "C": CARRIAGE_REV, "H": L["camera_assumption"]["required_hfov_deg"], "HB": L["camera_assumption"]["min_hfov_deg_overall"], "ME": L["camera_assumption"]["mount_error_deg"], "LZ": L["camera_assumption"]["lens_z_above_table"], "I5": IC["M5"], "I4": IC["M4"]}
def lens_table():
    t = L["camera_assumption"]["lens_height_table"]["hfov_deg"]
    rows = ["| lens HFOV | lowest lens z, +-%s deg mounting error (mast about %s mm taller than now) | lowest lens z, no mounting error |" % (VALUES["ME"], "N"), "|---|---|---|"]
    rows[0] = "| lens HFOV (deg) | lowest lens z above the table with +-%s deg mounting error (mm) | with no mounting error (mm) |" % VALUES["ME"]
    for h, v in t.items(): rows.append("| %s | %.0f | %.0f |" % (h, v["all_sets_min_lens_z_above_table_mm"], v["all_sets_min_lens_z_no_mount_error_mm"]))
    return "\n".join(rows)
def stamped(s):
    for k, v in VALUES.items(): s = re.sub(r"<!--%s-->[^<]*<!--/%s-->" % (k, k), "<!--%s-->%s<!--/%s-->" % (k, v, k), s)
    return re.sub(r"<!--T-->.*?<!--/T-->", lambda m: "<!--T-->\n%s\n<!--/T-->" % lens_table(), s, flags=re.S)
def problems(path=GUIDE):
    s = open(path).read(); bad = []
    if stamped(s) != s: bad.append("guide rev markers are stale (file rev %s, carriage rev %s): run stamp_rev.py" % (GEOM_REV, CARRIAGE_REV))
    bad += ["unmarked revision label in the guide: %r" % m.group(0) for m in BARE.finditer(s)]
    return bad
if __name__ == "__main__":
    if "--check" in sys.argv:
        b = problems(); print("\n".join(b) or "rev labels OK (file rev %s, carriage rev %s)" % (GEOM_REV, CARRIAGE_REV)); sys.exit(1 if b else 0)
    s = open(GUIDE).read(); open(GUIDE, "w").write(stamped(s)); print("stamped file rev %s, carriage rev %s" % (GEOM_REV, CARRIAGE_REV))
