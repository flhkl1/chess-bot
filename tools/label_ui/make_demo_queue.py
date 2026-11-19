#!/usr/bin/env python
"""Build a ~12 item demo queue into data/harvest/queue_demo/ from the dataset's fenit manifest."""
import json, random
from pathlib import Path

DS = Path("/home/andrew/berkeley/cs180/final_project/chess-bot-dataset/dataset")
OUT = Path(__file__).resolve().parents[2] / "data/harvest/queue_demo"
random.seed(0)
rows = [json.loads(l) for l in open(DS / "manifests/fenit.jsonl")][:4]
OUT.mkdir(parents=True, exist_ok=True)
with open(OUT / "queue.jsonl", "w") as f:
    for r in rows:
        for sq in random.sample(range(64), 3):
            t = r["labels"][sq]
            others = random.sample([c for c in range(13) if c != t], 2)
            probs = sorted([random.random() for _ in range(3)], reverse=True)
            g = [[c, round(p, 2)] for c, p in zip([t] + others, probs)]
            qid = f"{Path(r['path']).stem[:12]}_{sq}"
            f.write(json.dumps({"qid": qid, "image": str(DS / "images" / r["path"].removeprefix("images/")),
                                "corners": r["corners"], "sq": sq, "guesses": g, "labels": r["labels"],
                                "note": "demo", "group": r["group"]}) + "\n")
print("wrote", OUT / "queue.jsonl")
