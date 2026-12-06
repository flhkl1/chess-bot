import json, pathlib
d = pathlib.Path.home() / "Desktop/chess/chess-bot-long-arm/runs/20261205_205259"
rows = [json.loads(l) for l in (d / "joints.jsonl").read_text().splitlines() if l.strip()]
print("rows", len(rows), "keys", sorted(rows[0].keys())[:20])
sel = [r for r in rows if 102.5 <= r.get("t", 0) <= 106.5]
print("n in window", len(sel))
for r in sel[::max(1, len(sel)//14)]:
    keep = {k: (v if not isinstance(v, list) else [round(x, 1) if isinstance(x, (int, float)) else x for x in v]) for k, v in r.items() if k in ("t", "cmd", "meas", "q_cmd", "q_meas", "sent", "present", "load", "volt", "temp", "goal", "pos")}
    print(json.dumps(keep)[:230])
