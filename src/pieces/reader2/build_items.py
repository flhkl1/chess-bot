"""Items (path, corners a1h1h8a8, y, f, src, video) from dataset manifests, test-only sources."""
import json, os, random, sys
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "dataset")
OUT = os.path.expanduser("~/.cache/claude-scratch/percep-model/out")


def rows(name):
    return [json.loads(l) for l in open(f"{ROOT}/manifests/{name}.jsonl")]


def item(r, src):
    return {"id": r["path"], "path": f"{ROOT}/{r['path']}", "corners": r["corners"], "y": r["labels"], "f": r.get("f"), "src": src, "video": r["group"]}


def build():
    rnd = random.Random(0)
    it = []
    it += [item(r, "fenit") for r in rows("fenit") if r["corners"]]
    it += [item(r, "chessq") for r in rows("chessq") if r["corners"]]
    it += [item(r, "kripner") for r in rows("kripner") if r["corners"]][::5]
    for name, src in (("combined_test", "video_test"),):
        rs = [r for r in rows(name) if r["corners"] and r["source"] in ("yunkerchess", "chessflow")]
        rnd.shuffle(rs)
        it += [item(r, "video_" + r["source"]) for r in rs[:500]]
    return it


if __name__ == "__main__":
    it = build()
    os.makedirs(OUT, exist_ok=True)
    json.dump(it, open(f"{OUT}/online_items.json", "w"))
    import collections
    print(collections.Counter(x["src"] for x in it))
    ok = [x for x in it if os.path.exists(x["path"])]
    print(len(ok), "of", len(it), "exist")
