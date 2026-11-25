"""Run every set-adaptation method on cached features: `tune` picks temperatures / fusion weights on the TUNE episodes ONLY (val videos),
`eval` applies them unchanged to the eval episodes and writes per-board statistics (cb-9r03). CPU job.
  python run_eval.py tune --feat DIR --ep DIR --out params.json [--icl icl.pt]
  python run_eval.py eval --feat DIR --ep DIR --params params.json --out results.json [--icl icl.pt]"""
import argparse, collections, json, os, sys, time
import numpy as np, torch
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import methods as M

torch.set_num_threads(2)
TAUS = [0.02, 0.05, 0.1, 0.2]
WS = [0.25, 0.5, 1.0, 2.0, 4.0]
TTT_CFGS = [(s, l) for s in (20, 50, 100) for l in (0.01, 0.1)]
SIM = ("ncc", "dino", "one", "few")


class Episode:
    def __init__(self, F, ep, icl):
        self.F, self.ep, self.icl = F, ep, icl
        sid = ep["support"][0]
        self.sid = sid
        y = F.y[sid]
        self.sup = {"y": y, "h": F.get("h", sid), "h_aug": F.get("h", sid, True), "f_aug": F.get("f", sid, True), "g": F.get("g", sid)}
        self.sup["ncc_bank"] = M.ncc_bank(F.get("gray", sid)[0])
        self.present = set(int(c) for c in np.unique(y))
        self.ttt = {}

    def ttt_net(self, cfg):
        if cfg not in self.ttt:
            self.ttt[cfg] = M.ttt_fit(self.sup, steps=cfg[0], lam=cfg[1])
        return self.ttt[cfg]

    def query(self, F, qid, cfgs):
        q = {"h": F.get("h", qid), "f": F.get("f", qid), "g": F.get("g", qid), "gray": F.get("gray", qid)}
        s = self.sup
        raw = {}
        raw["ncc"] = M.ncc_scores(q["gray"][0], s["ncc_bank"], s["y"])
        raw["dino"] = M.class_max(M.l2n(q["g"][0]) @ M.l2n(s["g"][0]).T, s["y"])
        protos1, have = np.zeros((13, 512), np.float32), np.zeros(13, bool)
        for sq in range(64):
            c = s["y"][sq]
            if not have[c]:
                protos1[c], have[c] = M.l2n(s["h"][0][sq]), True
        raw["one"] = np.where(have[None], M.l2n(q["h"][0]) @ protos1.T, -np.inf)
        Ha = M.l2n(s["h_aug"])
        protosk, havek = np.zeros((13, 512), np.float32), np.zeros(13, bool)
        for c in np.unique(s["y"]):
            protosk[c], havek[c] = M.l2n(Ha[:, s["y"] == c].reshape(-1, 512).mean(0)), True
        raw["few"] = np.where(havek[None], M.l2n(q["h"][0]) @ protosk.T, -np.inf)
        for cfg in cfgs:
            raw[("ttt",) + cfg] = M.calibrated(M.ttt_predict(self.ttt_net(cfg), q))
        if self.icl is not None:
            raw["icl"] = M.softmax(M.icl_logits(self.icl, s["h"][0], s["y"], q["h"][0]))
        return raw


def decode(kind, raw, tau, w, pb, present):
    """-> (64,13) probabilities. w=None: method alone; else log-linear fusion with the base posterior pb."""
    if kind in SIM:
        pm, pres = M.sims_to_probs(raw, tau)
        pm = M.with_fallback(pm, pres, pb)
    else:
        pm = raw
    if w is None:
        return pm
    lp = np.log(pb + 1e-9) + w * np.log(pm + 1e-9)
    return M.softmax(lp)


def score(p, y):
    pred = p.argmax(1)
    m = y >= 0
    return M.board_stats(pred[m], y[m])


def load_icl(path):
    if not path or not os.path.exists(path):
        return None
    m = M.ICL()
    m.load_state_dict(torch.load(path, map_location="cpu"))
    return m.eval()


def tune(a):
    F = M.Feats(f"{a.feat}/tune")
    eps = json.load(open(f"{a.ep}/episodes_tune.json"))
    icl = load_icl(a.icl)
    acc = collections.defaultdict(lambda: np.zeros(4))  # piece_ok, occ, sq, n
    t0 = time.time()
    for ei, ep in enumerate(eps):
        E = Episode(F, ep, icl)
        for qid in ep["queries"]:
            if qid not in F.clean:
                continue
            y = F.y[qid]
            pb = F.base_probs(qid)
            raw = E.query(F, qid, TTT_CFGS)
            def add(key, p):
                st = score(p, y)
                acc[key] += [st["piece_ok"], st["occ"], st["sq"], st["n"]]
            add(("base",), pb)
            for k in SIM:
                for tau in TAUS:
                    add((k, tau, None), decode(k, raw[k], tau, None, pb, E.present))
                    for w in WS:
                        add((k, tau, w), decode(k, raw[k], tau, w, pb, E.present))
            for cfg in TTT_CFGS:
                add(("ttt", cfg, None), raw[("ttt",) + cfg])
                for w in WS:
                    add(("ttt", cfg, w), decode("ttt", raw[("ttt",) + cfg], 0, w, pb, E.present))
            if icl is not None:
                add(("icl", None), raw["icl"])
                for w in WS:
                    add(("icl", w), decode("icl", raw["icl"], 0, w, pb, E.present))
        print(f"tune episode {ei + 1}/{len(eps)} {time.time() - t0:.0f}s", flush=True)
    def val(v):
        return (v[0] / max(v[1], 1), v[2] / max(v[3], 1))
    best = {"base": val(acc[("base",)])}
    for k in SIM:
        alone = max(((t, None) for t in TAUS), key=lambda tw: val(acc[(k,) + tw]))
        fused = max(((t, w) for t in TAUS for w in WS), key=lambda tw: val(acc[(k,) + tw]))
        best[k] = {"alone": {"tau": alone[0], "tune": val(acc[(k,) + alone])}, "fused": {"tau": fused[0], "w": fused[1], "tune": val(acc[(k,) + fused])}}
    cfg_a = max(TTT_CFGS, key=lambda c: val(acc[("ttt", c, None)]))
    fused = max(((c, w) for c in TTT_CFGS for w in WS), key=lambda cw: val(acc[("ttt",) + cw]))
    best["ttt"] = {"alone": {"cfg": list(cfg_a), "tune": val(acc[("ttt", cfg_a, None)])}, "fused": {"cfg": list(fused[0]), "w": fused[1], "tune": val(acc[("ttt",) + fused])}}
    if icl is not None:
        w = max(WS, key=lambda w: val(acc[("icl", w)]))
        best["icl"] = {"alone": {"tune": val(acc[("icl", None)])}, "fused": {"w": w, "tune": val(acc[("icl", w)])}}
    json.dump(best, open(a.out, "w"), indent=1)
    print(json.dumps(best, indent=1))


def evaluate(a):
    P = json.load(open(a.params))
    F = M.Feats(f"{a.feat}/eval")
    eps = json.load(open(f"{a.ep}/episodes_eval.json"))
    icl = load_icl(a.icl)
    cfgs = [tuple(P["ttt"]["alone"]["cfg"]), tuple(P["ttt"]["fused"]["cfg"])]
    cfgs = list(dict.fromkeys(cfgs))
    rows, bins = [], collections.defaultdict(lambda: np.zeros((15, 3)))
    sup_pool = [e for e in eps]
    t0 = time.time()
    for ei, ep in enumerate(eps):
        E = Episode(F, ep, icl)
        wrong = None  # control: support from another SET (next episode of a different set_id)
        for j in range(1, len(eps)):
            o = eps[(ei + j) % len(eps)]
            if o["set_id"] != ep["set_id"]:
                wrong = Episode(F, o, icl)
                break
        for qid in ep["queries"]:
            if qid not in F.clean:
                continue
            y = F.y[qid]
            pb = F.base_probs(qid)
            raw = E.query(F, qid, cfgs)
            outs = {"base": pb}
            for k in SIM:
                pa, pf = P[k]["alone"], P[k]["fused"]
                outs[f"{k}_alone"] = decode(k, raw[k], pa["tau"], None, pb, E.present)
                outs[f"{k}_fused"] = decode(k, raw[k], pf["tau"], pf["w"], pb, E.present)
            ta, tf = P["ttt"]["alone"], P["ttt"]["fused"]
            outs["ttt_alone"] = raw[("ttt",) + tuple(ta["cfg"])]
            outs["ttt_fused"] = decode("ttt", raw[("ttt",) + tuple(tf["cfg"])], 0, tf["w"], pb, E.present)
            if icl is not None:
                outs["icl_alone"] = raw["icl"]
                outs["icl_fused"] = decode("icl", raw["icl"], 0, P["icl"]["fused"]["w"], pb, E.present)
            if wrong is not None:
                rw = wrong.query(F, qid, [])
                pf = P["few"]["fused"]
                outs["few_fused_WRONGSET"] = decode("few", rw["few"], pf["tau"], pf["w"], pb, wrong.present)
                if icl is not None:
                    outs["icl_fused_WRONGSET"] = decode("icl", rw["icl"], 0, P["icl"]["fused"]["w"], pb, wrong.present)
                    outs["icl_alone_WRONGSET"] = rw["icl"]
            m = y >= 0
            swapped = {}
            if icl is not None:  # decisive use-the-support test: support labels AND truth colour-swapped; only a model that reads the support gets it right
                ps = M.softmax(M.icl_logits(icl, E.sup["h"][0], M.swap_colour(E.sup["y"]), F.get("h", qid)[0]))
                swapped["icl_alone_SWAPPED"] = (ps, np.where(y < 0, y, M.swap_colour(y)))
            for name, p in list(outs.items()) + [(k, v[0]) for k, v in swapped.items()]:
                st = score(p, swapped[name][1] if name in swapped else y)
                st.update({"ep": ep["name"], "tier": ep["tier"], "src": ep["src"], "set_id": ep["set_id"], "q": qid, "method": name, "support_kind": ep["support_kind"],
                           "dist_from_start": ep["dist_from_start"], "coverage": float(np.mean([c in E.present for c in y[m] if c > 0])) if (y[m] > 0).any() else 1.0})
                rows.append(st)
                conf, pred = p.max(1)[m], p.argmax(1)[m]
                b = np.clip((conf * 15).astype(int), 0, 14)
                for bi, c, ok in zip(b, conf, pred == (swapped[name][1] if name in swapped else y)[m]):
                    bins[(ep["tier"], name)][bi] += [1, c, ok]
        print(f"eval episode {ei + 1}/{len(eps)} {ep['name']} {time.time() - t0:.0f}s", flush=True)
    json.dump({"rows": rows, "ece_bins": {f"{k[0]}|{k[1]}": v.tolist() for k, v in bins.items()}, "params": P}, open(a.out, "w"))
    print("wrote", a.out, len(rows))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["tune", "eval"])
    ap.add_argument("--feat", required=True)
    ap.add_argument("--ep", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--params", default=None)
    ap.add_argument("--icl", default=None)
    a = ap.parse_args()
    tune(a) if a.mode == "tune" else evaluate(a)
