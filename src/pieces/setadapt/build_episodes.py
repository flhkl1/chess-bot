"""Build set-adaptation episodes (cb-9r03) from the labelled manifests. Support choice uses ONLY the support board's own labels.
Writes OUT/items_{eval,tune,train}.json (boards to extract) and OUT/episodes_{eval,tune,train}.json.
  python build_episodes.py --out DIR
Episode: {name, tier, src, set_id, support: [ids], queries: [ids], support_kind, dist_from_start}
Tiers:  T1 fenit_start  | T2 video_start (support = board closest to the start layout, distance recorded)
        T4 ref_board    (support = ANY labelled board of the set: Fenit 5 supports, ChessQ/LaCrosse leave-one-out)
        TUNE = combined_val videos (never test), TRAIN = combined_train videos (ICL episodes, h+logits only)."""
import argparse, collections, json, os, random

START = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR"
PYOLO = "/home/andrew/berkeley/cs180/final_project/chess-bot-percep-yolo/dataset"
SCR = os.path.expanduser("~/.cache/claude-scratch/setadapt/data")


def fen2lab(fen):
    m = {c: i + 1 for i, c in enumerate("PNBRQK")}
    m.update({c.lower(): i + 7 for i, c in enumerate("PNBRQK")})
    out = []
    for r in fen.split()[0].split("/")[::-1]:
        for ch in r:
            out += [0] * int(ch) if ch.isdigit() else [m[ch]]
    return out


S0 = fen2lab(START)


def dist_start(y):
    return sum(a != b for a, b in zip(y, S0))


def resolve(rel):
    for root in (SCR, PYOLO):
        p = os.path.join(root, rel)
        if os.path.exists(p):
            return p
    return None


def rows(name):
    return [json.loads(line) for line in open(f"{PYOLO}/manifests/{name}.jsonl")]


def item(r, src):
    p = resolve(r["path"])
    if p is None or not r.get("corners") or not r.get("labels"):
        return None
    return {"id": r["path"], "path": p, "corners": r["corners"], "y": r["labels"], "f": r.get("f"), "src": src, "role": "plain", "group": r.get("group")}


def classes(y):
    return {v for v in y if v > 0}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--max_train_per_video", type=int, default=12)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rnd = random.Random(0)
    ev_items, ev_eps = {}, []

    def add(items, support_ids, store):
        for it in items:
            if it is None:
                continue
            store.setdefault(it["id"], dict(it))
            if it["id"] in support_ids:
                store[it["id"]]["role"] = "support"

    # ---- T1 + T4: Fenit
    fen = [x for x in (item(r, "fenit") for r in rows("fenit")) if x]
    st = [x for x in fen if dist_start(x["y"]) == 0]
    assert len(st) == 1, len(st)
    ev_eps.append({"name": "fenit_start", "tier": "T1", "src": "fenit", "set_id": "fenit", "support": [st[0]["id"]], "queries": [x["id"] for x in fen if x["id"] != st[0]["id"]],
                   "support_kind": "start", "dist_from_start": 0})
    best = max(fen, key=lambda x: (len(classes(x["y"])), -dist_start(x["y"]), x["id"]))
    pool = sorted((x for x in fen if x["id"] not in (best["id"], st[0]["id"])), key=lambda x: x["id"])
    sup = [best] + rnd.sample(pool, 4)
    for k, s in enumerate(sup):
        ev_eps.append({"name": f"fenit_ref{k}", "tier": "T4", "src": "fenit", "set_id": "fenit", "support": [s["id"]], "queries": [x["id"] for x in fen if x["id"] != s["id"]],
                       "support_kind": "ref_best" if k == 0 else "ref_random", "dist_from_start": dist_start(s["y"]), "n_classes": len(classes(s["y"]))})
    add(fen, {st[0]["id"]} | {s["id"] for s in sup}, ev_items)

    # ---- T4: ChessQ (collections with >= 2 verified-corner boards; 'Google Photos' mixes different sets, excluded), LaCrosse
    by = collections.defaultdict(list)
    for r in rows("chessq"):
        x = item(r, "chessq")
        if x and r["collection"] != "Google Photos":
            by[r["collection"]].append(x)
    groups = [(f"chessq_{c}", "chessq", xs) for c, xs in by.items()]
    lac = [x for x in (item(r, "lacrosse") for r in rows("lacrosse_chessvision_human_labelled")) if x]
    groups.append(("lacrosse", "lacrosse", lac))
    for sid, src, xs in groups:
        if len(xs) < 2:
            continue
        add(xs, {x["id"] for x in xs}, ev_items)
        for s in xs:
            ev_eps.append({"name": f"{sid}_{s['id'].split('/')[-1][:-4]}", "tier": "T4", "src": src, "set_id": sid, "support": [s["id"]], "queries": [x["id"] for x in xs if x["id"] != s["id"]],
                           "support_kind": "ref_loo", "dist_from_start": dist_start(s["y"]), "n_classes": len(classes(s["y"]))})

    def video_eps(name, srcs, tier, store, eps, prefix):
        byv = collections.defaultdict(list)
        for r in rows(name):
            if r["source"] in srcs:
                x = item(r, r["source"])
                if x:
                    byv[(r["source"], r["group"])].append(x)
        for (s, g), xs in sorted(byv.items()):
            if len(xs) < 3:
                continue
            xs.sort(key=lambda x: x["id"])
            sp = min(xs, key=lambda x: (dist_start(x["y"]), x["id"]))
            add(xs, {sp["id"]}, store)
            eps.append({"name": f"{prefix}_{s}_{g}", "tier": tier, "src": s, "set_id": f"{s}_{g}", "support": [sp["id"]], "queries": [x["id"] for x in xs if x["id"] != sp["id"]],
                        "support_kind": "closest_to_start", "dist_from_start": dist_start(sp["y"])})

    video_eps("combined_test", ("yunkerchess", "chessflow"), "T2", ev_items, ev_eps, "video")
    tune_items, tune_eps = {}, []
    video_eps("combined_val", ("chessflow", "robertramirez", "qatar2023"), "TUNE", tune_items, tune_eps, "val")

    # ---- training episodes for the in-context model (h + logits only)
    tr_items, tr_eps = {}, []
    byt = collections.defaultdict(list)
    for r in rows("combined_train"):
        if r["source"] in ("yunkerchess", "chessflow"):
            x = item(r, r["source"])
            if x:
                byt[(r["source"], r["group"])].append(x)
    for (s, g), xs in sorted(byt.items()):
        if len(xs) < 4:
            continue
        xs.sort(key=lambda x: x["id"])
        sp = min(xs, key=lambda x: (dist_start(x["y"]), x["id"]))
        rest = [x for x in xs if x["id"] != sp["id"]]
        rest = rnd.sample(rest, min(len(rest), a.max_train_per_video - 1))
        add([sp] + rest, {sp["id"]}, tr_items)
        tr_eps.append({"name": f"train_{s}_{g}", "tier": "TRAIN", "src": s, "set_id": f"{s}_{g}", "support": [sp["id"]], "queries": [x["id"] for x in rest],
                       "support_kind": "closest_to_start", "dist_from_start": dist_start(sp["y"])})
    for nm, its, eps in (("eval", ev_items, ev_eps), ("tune", tune_items, tune_eps), ("train", tr_items, tr_eps)):
        json.dump(list(its.values()), open(f"{a.out}/items_{nm}.json", "w"))
        json.dump(eps, open(f"{a.out}/episodes_{nm}.json", "w"))
        c = collections.Counter(e["tier"] + ":" + e["src"] for e in eps)
        print(nm, len(its), "boards", len(eps), "episodes", dict(c))


if __name__ == "__main__":
    main()
