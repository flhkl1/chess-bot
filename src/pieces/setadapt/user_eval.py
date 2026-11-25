"""The user's own pairs (cb-9r03): read each query image with every method, support = the start image of the same set, and render one deck image per
query (baseline and methods side by side). Ground truth of the queries is a DRAFT until the user confirms it; panels are grey (unscored) while y is None.
  python user_eval.py --feat DIR/user --params params.json --out DECKDIR [--icl icl.pt] [--truth truth.json]"""
import argparse, json, os, sys
import cv2, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import methods as M, run_eval as R
from deck import panel, sheet

PAIRS = [("user_5", "user_6", "B"), ("user_7", "user_8", "C")]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--feat", required=True); ap.add_argument("--params", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--icl", default=None); ap.add_argument("--truth", default=None, help="json {query_id: 64 labels, -1 hidden}")
    ap.add_argument("--items", default=os.path.expanduser("~/.cache/claude-scratch/setadapt/ep/items_user.json"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    P = json.load(open(a.params))
    F = M.Feats(a.feat)
    icl = R.load_icl(a.icl)
    items = {i["id"]: i for i in json.load(open(a.items))}
    truth = json.load(open(a.truth)) if a.truth else {}
    cfgs = list(dict.fromkeys([tuple(P["ttt"]["alone"]["cfg"]), tuple(P["ttt"]["fused"]["cfg"])]))
    summary = {}
    for n, (sid, qid, tag) in enumerate(PAIRS, 1):
        for sup_id, kind in ((sid, "same-set start"), ([p for p in PAIRS if p[2] != tag][0][0], "WRONG-set start (control)")):
            E = R.Episode(F, {"support": [sup_id], "queries": [qid], "name": "u", "tier": "U", "src": "user", "set_id": tag, "support_kind": "start", "dist_from_start": 0}, icl)
            pb = F.base_probs(qid)
            raw = E.query(F, qid, cfgs)
            outs = {"base reader (no support)": pb}
            for k, nm in (("ncc", "template NCC"), ("dino", "template DINO feat"), ("one", "one-shot"), ("few", "few-shot")):
                outs[nm + " alone"] = R.decode(k, raw[k], P[k]["alone"]["tau"], None, pb, E.present)
                outs[nm + " + base"] = R.decode(k, raw[k], P[k]["fused"]["tau"], P[k]["fused"]["w"], pb, E.present)
            outs["TTT head alone"] = raw[("ttt",) + tuple(P["ttt"]["alone"]["cfg"])]
            outs["TTT head + base"] = R.decode("ttt", raw[("ttt",) + tuple(P["ttt"]["fused"]["cfg"])], 0, P["ttt"]["fused"]["w"], pb, E.present)
            if icl is not None:
                outs["in-context alone"] = raw["icl"]
                outs["in-context + base"] = R.decode("icl", raw["icl"], 0, P["icl"]["fused"]["w"], pb, E.present)
            y = np.array(truth[qid]) if qid in truth else None
            img = cv2.imread(items[qid]["path"])
            c = np.array(items[qid]["corners"], float)
            x0, y0 = np.maximum(c.min(0) - 120, 0).astype(int)
            x1, y1 = (c.max(0) + 120).astype(int)
            panels = []
            for name, p in outs.items():
                pred = p.argmax(1)
                t = name
                if y is not None:
                    m = y >= 0
                    t += f"  {100 * np.mean(pred[m] == y[m]):.0f}% sq"
                    summary[f"{qid}|{kind}|{name}"] = float(np.mean(pred[m] == y[m]))
                panels.append(panel(img, c, pred, y, t, crop=(x0, y0, x1, y1), scale=min(1.0, 900 / (x1 - x0))))
            cv2.imwrite(f"{a.out}/{n}_{qid}_{'same' if kind.startswith('same') else 'wrong'}.png", sheet(panels, 2))
            open(f"{a.out}/{n}_{qid}_{'same' if kind.startswith('same') else 'wrong'}.png.txt", "w").write(
                f"Query {qid} (set {tag}), support = {kind} image {sup_id}. Panels: base reader, then each method alone and fused with the base. "
                + ("Colours: green right, orange right type wrong colour, red wrong." if y is not None else "GROUND TRUTH NOT CONFIRMED YET: letters are predictions, grey = unscored. Upper-case = white.") + "\n")
    json.dump(summary, open(f"{a.out}/summary.json", "w"), indent=1)


if __name__ == "__main__":
    main()
