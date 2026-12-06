"""Collect the rail manual pages into pages/, write manifest.json and manual.pdf.  python build_manifest.py <rendered pages dir>"""
import json, sys, pathlib, shutil
from PIL import Image
HERE = pathlib.Path(__file__).parent; SRC = pathlib.Path(sys.argv[1]); PG = HERE/"pages"; PG.mkdir(exist_ok=True)
pages = json.load(open(SRC/"pages.json"))
def key(p):
    i = p["id"]
    if i == "cover": return (0, 0, "")
    if i == "stop": return (9, 0, "")
    n = i.replace("step_", "").replace("_", ".")
    num = ''.join(c for c in n if c.isdigit() or c == '.'); suf = ''.join(c for c in n if c.isalpha()); a, b = (num.split('.')+['0'])[:2]
    return (int(a) if a else 0, int(b) if b else 0, suf)
if "--keep-order" not in sys.argv: pages.sort(key=key)
ims = []
for p in pages:
    shutil.copy(SRC/p["image"], PG/p["image"]); ims.append(Image.open(PG/p["image"]).convert("RGB").resize((1600, 1600)))
ims[0].save(HERE/"manual.pdf", save_all=True, append_images=ims[1:], resolution=150.0)
json.dump(dict(title="Simul rail option A (V-wheels) on a 2x4 deck: build manual (DRAFT, not final)" if "--keep-order" in sys.argv else "Simul rail on a 2x4 deck: build manual (DRAFT, not final)", banner="Draft: wheel bench test (#229), station positions (#345, #315), chain-side board edge and the arm base hold-down (#61) are open.", pages=pages), open(HERE/"manifest.json", "w"), indent=1)
print([p["id"] for p in pages])
