"""Option B numbers (cb-9r03): the in-context model as a SECOND OPINION that only triggers a wrist look. A square is flagged when the model's argmax
differs from the base reader's (optionally only when the base is unsure). Per group of eval (support, query) pairs: flags per board read
(= expected wrist looks per read), the fraction of the base reader's real errors the flags cover (recall), and the false-flag rate (flags on squares
the base had right, as a share of flags, and as a share of all base-right squares). A plain 'base is unsure' rule is the no-model comparison.
  python second_opinion.py --feat DIR --ep DIR --icl v1=ckpt [--icl v2=ckpt ...] --out second_opinion.json"""
import argparse, collections, json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import methods as M
import run_eval as R

GROUPS = {"Fenit start support (T1)": lambda e: e["tier"] == "T1", "test videos (T2)": lambda e: e["tier"] == "T2",
          "Fenit reference board (T4)": lambda e: e["tier"] == "T4" and e["src"] == "fenit", "ChessQ (T4)": lambda e: e["tier"] == "T4" and e["src"] == "chessq",
          "LaCrosse (T4)": lambda e: e["tier"] == "T4" and e["src"] == "lacrosse"}
RULES = [("model disagrees", None), ("model disagrees AND base p<0.9", 0.9), ("model disagrees AND base p<0.99", 0.99)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--feat", required=True); ap.add_argument("--ep", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--icl", action="append", required=True)
    a = ap.parse_args()
    F = M.Feats(f"{a.feat}/eval", keys=("logits", "h"))
    eps = json.load(open(f"{a.ep}/episodes_eval.json"))
    models = {kv.split("=")[0]: R.load_icl(kv.split("=")[1]) for kv in a.icl}
    S = collections.defaultdict(lambda: collections.Counter())
    for ep in eps:
        sid = ep["support"][0]
        sy, sh = F.y[sid], F.get("h", sid)[0]
        for g, sel in GROUPS.items():
            if not sel(ep):
                continue
            for qid in ep["queries"]:
                if qid not in F.clean:
                    continue
                y = F.y[qid]; ok = y >= 0
                pb = F.base_probs(qid); base = pb.argmax(1); pmax = pb.max(1)
                bw = (base != y) & ok; br = (base == y) & ok
                hq = F.get("h", qid)[0]
                sets = {"no model: base p<0.9": pmax < 0.9, "no model: base p<0.99": pmax < 0.99}
                for m, net in models.items():
                    icl = M.softmax(M.icl_logits(net, sh, sy, hq)).argmax(1)
                    for name, thr in RULES:
                        sets[f"{m}: {name}"] = (icl != base) & ((pmax < thr) if thr else True)
                for rule, flag in sets.items():
                    C = S[(g, rule)]
                    f = flag & ok
                    C["boards"] += 1; C["flags"] += int(f.sum()); C["base_errors"] += int(bw.sum()); C["errors_flagged"] += int((f & bw).sum())
                    C["false_flags"] += int((f & br).sum()); C["base_right"] += int(br.sum())
                    C["boards_with_error"] += int(bw.any()); C["boards_with_error_all_flagged"] += int(bw.any() and (f & bw).sum() == bw.sum())
    lines = ["\n## Option B: the in-context model as a second opinion that triggers a wrist look\n",
             "A flagged square = one wrist look. `flags/board` = expected wrist looks per board read; `recall` = share of the base reader's wrong squares that are flagged; `false-flag share` = flags that fall on squares the base had RIGHT; `base-right squares flagged` = share of all base-right squares flagged. `boards fully covered` = boards whose every base error is flagged (those would be fully repaired by looks). The `no model` rows flag squares where the base reader itself is unsure and need no extra model.\n"]
    out = {}
    for g in GROUPS:
        lines.append(f"\n### {g}\n\n| rule | flags/board | base errors/board | recall | false-flag share | base-right squares flagged | boards fully covered (of boards with an error) |\n|---|---|---|---|---|---|---|")
        for (gg, rule), C in S.items():
            if gg != g:
                continue
            n = C["boards"]
            row = {"flags_per_board": C["flags"] / n, "errors_per_board": C["base_errors"] / n, "recall": C["errors_flagged"] / max(C["base_errors"], 1),
                   "false_flag_share": C["false_flags"] / max(C["flags"], 1), "right_flagged": C["false_flags"] / max(C["base_right"], 1),
                   "full": (C["boards_with_error_all_flagged"], C["boards_with_error"])}
            out[f"{g}|{rule}"] = row
            lines.append(f"| {rule} | {row['flags_per_board']:.2f} | {row['errors_per_board']:.2f} | {100 * row['recall']:.0f}% | {100 * row['false_flag_share']:.0f}% | {100 * row['right_flagged']:.1f}% | {row['full'][0]} of {row['full'][1]} |")
    json.dump(out, open(a.out, "w"), indent=1)
    open(a.out.replace(".json", ".md"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
