"""Collect every scorer output of the backbone comparison into ONE table (results/pieces/backbones/table.json + table.md).
  python aggregate.py --eval_dir <data checkout>/results/pieces/multiset/eval --models dinov2_s dinov2_b ... [--ref multiset_vits_upright]
Per model: in-domain (held-out videos, ChessReD2K test with GT corners), UNSEEN (ChessQ verified-30 and automatic-50, Fenit, Kripner king/occupancy/moves on the fixed-camera grid),
per-class recall (held-out videos), per-elevation bins (videos, Fenit), generalisation gap, params and latency (latency.json)."""
import argparse
import json
import os
import re

L = re.compile(r"(?P<tag>\S+) elev (?P<bin>\S+)\s+n=\s*(?P<n>\d+) squares (?P<sq>[\d.]+)% \(CI [\d.-]+\) exact (?P<k>\d+)/(?P<N>\d+) \([\d]+%\) occ (?P<occ>[\d.]+) colour (?P<col>[\d.]+) type (?P<typ>[\d.]+)")


def fenit(p):
    out = {}
    for line in open(p):
        m = L.search(line)
        if m:
            out[m["bin"]] = {"n": int(m["N"]), "squares": float(m["sq"]), "exact": 100 * int(m["k"]) / int(m["N"]), "occ": float(m["occ"]), "colour": float(m["col"]), "type": float(m["typ"])}
    return out


def chessq(p):
    out = {}
    for line in open(p):
        m = re.match(r"(auto|verified)\s+orientation=auto\s+photos 50 detected (\d+): squares ([\d.]+)%\s+exact (\d+)/50\s+mean wrong ([\d.]+)", line)
        if m:
            det = int(m[2])
            if m[1] == "auto":  # all 50 photos (undetected count as all wrong)
                out["auto50"] = {"squares": float(m[3]), "exact": 2 * int(m[4]), "exact_k": int(m[4]), "n": 50, "detected": det}
            else:  # verified: score over the detected (eye-verified) 30 photos
                out["verified30"] = {"squares": float(m[3]) * 50 / det, "exact": 100 * int(m[4]) / det, "exact_k": int(m[4]), "n": det}
    return out


def king(p):
    out = {}
    for line in open(p):
        m = re.match(r"\S+\|cons\|all259\s+a-f: occ ([\d.]+)% .*? top ([\d.]+)% .*? move\(a\) ([\d.]+)% .*? move\(b\) ([\d.]+)%", line)
        if m:
            out.update({"occ": float(m[1]), "top": float(m[2]), "move_a": float(m[3]), "move_b": float(m[4])})
        if line.startswith("{"):
            d = json.loads(line.replace("'", '"'))
            kc = list(d.values())[0]["king_called"]
            out["king_type"] = 100 * kc["K"] / max(sum(kc.values()), 1)
    return out


def one(ed, name):
    d = os.path.join(ed, name)
    r = {"name": name}
    v = json.load(open(f"{d}/video_test.stats.json"))
    r["video"] = {"squares": v["all"]["squares"], "exact": v["all"]["exact"], "exact_ci": v["all"]["exact_ci"], "recall": v["all"]["recall"], "mean_wrong": v["all"]["mean_wrong"],
                  "elev": {k: {"n": v[k]["n"], "exact": v[k]["exact"], "squares": v[k]["squares"]} for k in v if k.startswith("elev ")}}
    c = json.load(open(f"{d}/chessred_report.json"))[name]["all test"]
    r["chessred"] = {"squares": 100 * c["acc_gt"], "exact": 100 * c["all64_gt"], "exact_ci": [100 * x for x in c["all64_gt_ci"]]}
    r["chessq"] = chessq(f"{d}/chessq_after.log")
    r["fenit"] = fenit(f"{d}/fenit.log")
    r["kripner"] = king(f"{d}/king.log")
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--eval_dir", required=True)
    ap.add_argument("--models", nargs="+", required=True)
    ap.add_argument("--latency", default="results/pieces/backbones/latency.json")
    ap.add_argument("--out", default="results/pieces/backbones")
    a = ap.parse_args()
    lat = {r["name"]: r for r in json.load(open(a.latency))["rows"]} if os.path.exists(a.latency) else {}
    rows = []
    for m in a.models:
        try:
            r = one(a.eval_dir, m)
        except Exception as e:  # noqa: BLE001
            print("skip", m, repr(e)[:100])
            continue
        r["lat"] = lat.get(m.replace("multiset_vits_upright", "dinov2_s"), {})
        unseen = [r["chessq"]["auto50"]["exact"], r["fenit"]["all"]["exact"]] if r["chessq"] and r["fenit"] else []
        r["unseen_mean_exact"] = sum(unseen) / len(unseen) if unseen else None
        r["gap"] = r["video"]["exact"] - r["unseen_mean_exact"] if unseen else None
        rows.append(r)
    os.makedirs(a.out, exist_ok=True)
    json.dump(rows, open(f"{a.out}/table.json", "w"), indent=1)
    h = "| model | params M | GPU ms/board | video sq/exact | ChessReD exact | ChessQ-50 sq/exact | ChessQ-30 sq/exact | Fenit sq/exact | Fenit type | Kripner king type / move(a) | unseen exact (ChessQ50+Fenit)/2 | gap |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n"
    for r in rows:
        q, q3, f, k, la = r["chessq"].get("auto50", {}), r["chessq"].get("verified30", {}), r["fenit"].get("all", {}), r["kripner"], r["lat"]
        h += (f"| {r['name']} | {la.get('params_M', '')} | {la.get('gpu_ms_per_board', '')} | {r['video']['squares']:.1f} / {r['video']['exact']:.1f} | {r['chessred']['exact']:.1f} | "
              f"{q.get('squares', 0):.1f} / {q.get('exact', 0):.0f} | {q3.get('squares', 0):.1f} / {q3.get('exact', 0):.0f} | {f.get('squares', 0):.1f} / {f.get('exact', 0):.0f} | {f.get('type', 0):.1f} | "
              f"{k.get('king_type', 0):.0f}% / {k.get('move_a', 0):.0f}% | {r['unseen_mean_exact'] or 0:.1f} | {r['gap'] or 0:.1f} |\n")
    open(f"{a.out}/table.md", "w").write(h)
    print(h)


if __name__ == "__main__":
    main()
