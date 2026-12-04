"""Collect the page PNGs into manual/pages/, write manifest.json and manual.pdf.  python build_manifest.py <out dir with m6/ and s2/>"""
import json, sys, pathlib, shutil
from PIL import Image
HERE = pathlib.Path(__file__).parent; SRC = pathlib.Path(sys.argv[1]); PG = HERE/"pages"; PG.mkdir(exist_ok=True)
allp = {}
for js in (SRC/"s2"/"m_steps_pages.json", SRC/"m6"/"m6_pages.json", SRC/"s3"/"pil_pages.json", SRC/"s3"/"s3_pages.json"):
    for p in json.load(open(js)): p["_src"] = js.parent; allp[p["id"]] = p
def key(i):
    if i == "m_cover": return (0, 0, "")
    if i == "m_STOP": return (9, 0, "")
    if i == "m_next": return (9, 1, "")
    n = i[1:].replace("_", ".")
    if n.startswith("T"): return (2, int(n[2:]), "")
    num = ''.join(ch for ch in n if ch.isdigit() or ch == '.'); suf = ''.join(ch for ch in n if ch.isalpha()); a_, b_ = (num.split('.')+['0'])[:2]
    return (1 if a_ == "0" else 3, int(a_)*10+int(b_), suf)
order = sorted(allp, key=key); man = []; ims = []
for i in order:
    p = allp[i]; shutil.copy(p["_src"]/p["image"], PG/p["image"])
    if p.get("pdf"): shutil.copy(p["_src"]/p["pdf"], PG/p["pdf"])
    man.append({k: v for k, v in p.items() if not k.startswith("_")}); 
    ims.append(Image.open(PG/p["image"]).convert("RGB").resize((1600, 1600)) if not p.get("print_size") else Image.open(PG/p["image"]).convert("RGB").resize((1600, int(1600*3300/2550))))
ims[0].save(HERE/"manual.pdf", save_all=True, append_images=ims[1:], resolution=150.0)
json.dump(dict(title="Long SO-101 follower: build manual (PROTOTYPE, not final)", banner="Prototype: open checks T5 steel-pin boss, T4 spring rate, T11 clamp pull test (tracked in #138).", pages=man), open(HERE/"manifest.json", "w"), indent=1)
print([m["id"] for m in man])
