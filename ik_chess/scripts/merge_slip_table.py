"""Merge per-mu outputs of grip_probe.py into ik_chess/assets/slip_table.json (the table the time law reads): python scripts/merge_slip_table.py a.json b.json ..."""
import json, sys
from pathlib import Path
out = Path(__file__).resolve().parents[1] / "ik_chess" / "assets" / "slip_table.json"
tab = json.load(open(out)) if out.exists() else {}
for f in sys.argv[1:]:
    for mu, t in json.load(open(f)).items():
        tab.setdefault(mu, {}).update({typ: dict(mass=v["mass"], a_slip=v["a_slip"]) for typ, v in t.items()})
json.dump(tab, open(out, "w"), indent=1)
print("wrote", out, sorted(tab))
