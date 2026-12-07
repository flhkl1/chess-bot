"""Flatten an OrcaSlicer system profile (resolve the `inherits` chain) so the CLI can load it with --load-settings.
usage: flatten_profile.py <profiles_dir/Vendor> <kind: machine|process|filament> "<profile name>" out.json [key=value ...]"""
import json, sys, pathlib
vendor, kind, name, out = sys.argv[1:5]
over = dict(a.split("=", 1) for a in sys.argv[5:])
idx = {}
for f in pathlib.Path(vendor, kind).glob("*.json"):
    try: d = json.load(open(f))
    except Exception: continue
    idx[d.get("name")] = d
def resolve(n):
    d = idx[n]; base = resolve(d["inherits"]) if d.get("inherits") else {}
    base = dict(base); base.update({k: v for k, v in d.items() if k != "inherits"}); return base
r = resolve(name); r["name"] = name; r.update(over)
r.pop("inherits", None); r["from"] = "User"
json.dump(r, open(out, "w"), indent=1)
