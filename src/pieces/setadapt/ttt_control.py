"""Wrong-set control for head-only TTT (trunk LoRA not run) (cb-9r03). Same protocol as run_eval.py: TTT head fitted on the support, fused with the
base as tuned on val videos (params.json), but also with support from THREE other sets. Writes run_eval-format rows for report.py.
  python ttt_control.py --feat DIR --ep DIR --params params.json --out results_ttt.json"""
import argparse, collections, json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import methods as M
import run_eval as R


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--feat", required=True); ap.add_argument("--ep", required=True); ap.add_argument("--params", required=True); ap.add_argument("--out", required=True)
    a = ap.parse_args()
    P = json.load(open(a.params))
    F = M.Feats(f"{a.feat}/eval")
    eps = [e for e in json.load(open(f"{a.ep}/episodes_eval.json")) if e["tier"] in ("T1", "T4")]
    allep = json.load(open(f"{a.ep}/episodes_eval.json"))
    cfg_a, cfg_f = tuple(P["ttt"]["alone"]["cfg"]), tuple(P["ttt"]["fused"]["cfg"])
    cfgs = list(dict.fromkeys([cfg_a, cfg_f]))
    rows = []
    cache = {}

    def wrong_eps(ei_name, set_id):
        others = [e for e in allep if e["set_id"] != set_id and e["tier"] in ("T1", "T2", "T4")]
        step = max(1, len(others) // 3)
        return [others[(hash(ei_name) % step) + k * step] for k in range(3)]

    for ei, ep in enumerate(eps):
        E = R.Episode(F, ep, None)
        W = [cache.setdefault(w["name"], R.Episode(F, w, None)) for w in wrong_eps(ep["name"], ep["set_id"])]
        for qid in ep["queries"]:
            if qid not in F.clean:
                continue
            y = F.y[qid]; pb = F.base_probs(qid)
            outs = {"base": pb}
            raw = E.query(F, qid, cfgs)
            outs["ttt_alone"] = raw[("ttt",) + cfg_a]
            outs["ttt_fused"] = R.decode("ttt", raw[("ttt",) + cfg_f], 0, P["ttt"]["fused"]["w"], pb, E.present)
            for k, w in enumerate(W):
                rw = w.query(F, qid, cfgs)
                tag = "" if k == 0 else str(k + 1)
                if k == 0:
                    outs["ttt_alone_WRONGSET"] = rw[("ttt",) + cfg_a]
                outs[f"ttt_fused_WRONGSET{tag}"] = R.decode("ttt", rw[("ttt",) + cfg_f], 0, P["ttt"]["fused"]["w"], pb, w.present)
            for name, p in outs.items():
                st = R.score(p, y)
                st.update({"ep": ep["name"], "tier": ep["tier"], "src": ep["src"], "set_id": ep["set_id"], "q": qid, "method": name, "support_kind": ep["support_kind"],
                           "dist_from_start": ep["dist_from_start"], "coverage": float(np.mean([c in E.present for c in y[y >= 0] if c > 0])) if (y > 0).any() else 1.0})
                rows.append(st)
        print(f"ttt control {ei + 1}/{len(eps)} {ep['name']}", flush=True)
    json.dump({"rows": rows, "ece_bins": {}, "params": P}, open(a.out, "w"))


if __name__ == "__main__":
    main()
