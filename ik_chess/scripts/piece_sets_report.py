"""Aggregate results/piece_sets/test_*.json into results/piece_sets/summary.md, summary.json and charts."""
import json, glob
from collections import defaultdict
from pathlib import Path
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
R = Path(__file__).resolve().parents[2] / "results" / "piece_sets"
runs = defaultdict(list)       # (set, square) -> castle runs
sweeps, meta = {}, {}
for f in sorted(glob.glob(str(R / "test_*.json"))):
    d = json.load(open(f))
    key = (d["set"], round(d["square_mm"], 2))
    meta[key] = d
    for c in d["castles"]:
        runs[key].append(c)
    if d["sweep"]:
        sweeps[key] = d["sweep"]
keys = sorted(set(runs) | set(sweeps), key=lambda k: (-(meta[k].get("king_h_mm") or 0), k))
H = "| set | square mm | king mm | castle runs ok | failures (case, seed: phase) | rook-grasp clearance next to castled king (mm) | grasp sweep ok | min sweep clr mm (piece, limiting part) |"
lines = [H, "|" + "---|" * 8]
summ = []
for k in keys:
    allc = runs.get(k, [])
    nhome = sum(c["phase"] == "home" for c in allc)          # black arm could not leave home (board-size / ready-pose limit, not castling): not counted
    cs = [c for c in allc if c["phase"] != "home"]
    ok = sum(c["ok"] for c in cs)
    fails = "; ".join(f"{c['case']} s{c['seed']}: {c['phase']}" for c in cs if not c["ok"])
    gr = [c["rook_grasp"]["clear_mm"] for c in cs if c.get("rook_grasp", {}).get("clear_mm") is not None]
    sw = sweeps.get(k, [])
    mn = min((x for x in sw if x["clear_mm"] is not None), key=lambda x: x["clear_mm"], default=None)
    lim = "" if mn is None else f"{mn['clear_mm']} ({mn['piece']}, {(mn['limiting'] or {}).get('arm_body', '')})"
    lines.append(f"| {k[0]} | {k[1]:g} | {meta[k]['king_h_mm']:.0f} | {ok}/{len(cs)}{f' (+{nhome} home-fail)' if nhome else ''} | {fails or '-'} | {min(gr) if gr else '-'}..{max(gr) if gr else '-'} | {sum(x['ok'] for x in sw)}/{len(sw)} | {lim} |")
    summ.append(dict(set=k[0], square_mm=k[1], king_mm=meta[k]["king_h_mm"], castle_ok=ok, castle_n=len(cs), fails=[dict(case=c["case"], seed=c["seed"], phase=c["phase"], why=c["why"]) for c in cs if not c["ok"]],
                     rook_grasp_clear_mm=gr, sweep_ok=sum(x["ok"] for x in sw), sweep_n=len(sw), sweep_min=mn))
(R / "summary.md").write_text("\n".join(lines) + "\n")
json.dump(summ, open(R / "summary.json", "w"), indent=1, default=float)
print("\n".join(lines))
# chart 1: castling success rate vs king height; chart 2: rook-grasp margin vs king height
fig, ax = plt.subplots(1, 2, figsize=(13, 5))
for k in keys:
    cs = [c for c in runs.get(k, []) if c["phase"] != "home"]
    if not cs:
        continue
    kh = meta[k]["king_h_mm"]
    ax[0].scatter(kh, sum(c["ok"] for c in cs) / len(cs), s=40 + 12 * len(cs), c="tab:red" if k[0].startswith("polyhaven") else "tab:blue")
    ax[0].annotate(f"{k[0]}@{k[1]:g}", (kh, sum(c["ok"] for c in cs) / len(cs)), fontsize=6, rotation=20)
    gr = [c["rook_grasp"]["clear_mm"] for c in cs if c.get("rook_grasp", {}).get("clear_mm") is not None]
    if gr:
        ax[1].scatter([kh] * len(gr), gr, c="tab:red" if k[0].startswith("polyhaven") else "tab:blue", s=14)
ax[0].set_xlabel("king height (mm)"); ax[0].set_ylabel("fraction of castling runs that succeeded"); ax[0].set_title("Castling success (red: current x1.84 set)")
ax[1].set_xlabel("king height (mm)"); ax[1].set_ylabel("planner clearance of the rook grasp beside the castled king (mm)"); ax[1].axhline(0.6, ls="--", c="k"); ax[1].set_title("Static grasp margin (required 0.6 mm)")
plt.tight_layout(); plt.savefig(R / "castle_summary.png", dpi=130)
