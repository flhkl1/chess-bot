"""Turn the user's label_pairs answers (last line per image wins) into an extract.py items file. Starts are supports, queries plain. Squares the user
marked hidden (-1) stay -1 in queries and are not scored."""
import argparse, json
ap = argparse.ArgumentParser()
ap.add_argument("--answers", required=True); ap.add_argument("--out", required=True)
ap.add_argument("--images", default="/home/andrew/.cache/claude-scratch/setadapt/user_images")
a = ap.parse_args()
last = {}
for line in open(a.answers):
    r = json.loads(line); last[r["id"]] = r
files = {"5": "5.png", "6": "6.png", "7": "7.png", "8": "8.png", "1b": "1b.png", "2": "2.png", "3": "3.png", "4": "4.png"}
starts = {"5", "7", "1b", "3"}
items = []
for k, f in files.items():
    r = last[k]
    if k in starts:
        assert min(r["labels"]) >= 0, f"start {k} has hidden squares"
    items.append({"id": f"user_{k}", "path": f"{a.images}/{f}", "corners": r["corners"], "y": r["labels"], "role": "support" if k in starts else "plain", "src": "user",
                  "confirmed": bool(r["corners_ok"] and r["labels_ok"])})
json.dump(items, open(a.out, "w"))
print({i["id"]: i["confirmed"] for i in items})
