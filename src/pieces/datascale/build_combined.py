"""Combined training manifests for the backbone study / YOLO: every manifest row with labels+corners from dataset/manifests/*.jsonl
(old, local images) and the data-scale manifests ds_*.jsonl (store='drive'), minus the held-out test-only sets.
Writes dataset/manifests/combined_{train,val,test}.jsonl and a stats json. Splits stay by video/game; `rejected` rows are dropped.
Held out always (never in train/val): fenit, chessq, kripner."""
import glob, json, os, collections
D = "dataset/manifests"
HELD = {"fenit", "chessq", "kripner"}
out = {s: [] for s in ("train", "val", "test")}
stats = collections.Counter()
for f in sorted(glob.glob(f"{D}/*.jsonl")):
    b = os.path.basename(f)
    if b.startswith("combined_"): continue
    for l in open(f):
        r = json.loads(l)
        if r["source"] in HELD or not r.get("labels") or not r.get("corners"): continue
        sp = {"validation": "val"}.get(r["split"], r["split"])
        if sp not in out: continue
        r.setdefault("store", "repo"); r.setdefault("frame_kind", "official"); r["split"] = sp
        out[sp].append(r); stats[(r["source"], sp, r["store"])] += 1
# harvest-scale merged manifest (lichess-broadcast streams): event-level splits kept; frames on Drive under images/<source>/...; per-set weight cap
HV = "/home/andrew/berkeley/cs180/final_project/chess-bot-harvest2/data/harvest/merged_manifest.jsonl"
CAP = 50  # a set counts at most like 50 rows: weight = min(1, CAP / n_set_rows)
if os.path.exists(HV):
    H = [json.loads(l) for l in open(HV)]
    n_set = collections.Counter(r["set"] for r in H)
    MASK = json.load(open(f"{D}/qatar_mask.json")) if os.path.exists(f"{D}/qatar_mask.json") else {}
    for r in H:
        r = {k: v for k, v in r.items() if k not in ("image", "note")}
        if r["path"] in MASK:  # Qatar: static on-screen 2D-board strip blacked out in the Drive copy; squares >10% covered are ignored (no loss)
            r["overlay_masked"] = True; r["ignore_squares"] = MASK[r["path"]]["ignore_squares"]
        r["store"] = "drive"; r["frame_kind"] = "official"; r["weight"] = round(min(1.0, CAP / n_set[r["set"]]), 3)
        sp = {"validation": "val"}.get(r["split"], r["split"])
        r["split"] = sp; out[sp].append(r); stats[("harvest:" + r["source"], sp, "drive")] += 1
for s, rows in out.items():
    with open(f"{D}/combined_{s}.jsonl", "w") as fo: fo.writelines(json.dumps(r) + "\n" for r in rows)
json.dump({f"{k[0]}|{k[1]}|{k[2]}": v for k, v in sorted(stats.items())}, open("results/data_scale/combined_stats.json", "w"), indent=1)
print({s: len(v) for s, v in out.items()})
