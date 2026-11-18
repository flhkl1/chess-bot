# ruff: noqa: SIM115
"""F run report: compares original multiset, cr3 and the F model (tag given) on every set and on the overhead cases; prints a markdown table and writes a slide to the overhead deck.
  python f_report.py <F tag> [<F label>]"""
import json
import sys

import numpy as np

sys.path[:0] = ["src/pieces/real/stress"]
import deck_lib as L

F = sys.argv[1]
LAB = sys.argv[2] if len(sys.argv) > 2 else "F"
RM, RS = "results/pieces/multiset", "results/pieces/real/stress"
models = [("multiset_vits_upright", "multiset", "original multiset (upright crop)"), ("multiset_cr3", "cr3", "cr3 (ChessReD x3)"), (F, F.replace("multiset_", ""), LAB)]


def load(p):
    return json.load(open(p))


rows = []
K = load("results/pieces/overhead/king_eval.json")
X = load("results/pieces/overhead/king_extras.json")
for name, ktag, lab in models:
    vt = load(f"{RM}/eval/{name}/video_test.stats.json")["all"]
    cr = load(f"{RM}/eval/{name}/chessred_report.json")
    cr = cr[next(iter(cr))]["all test"]
    fe = load(f"{RS}/fenit/fenit_all_{'multiset_vits_upright' if name == 'multiset_vits_upright' else name}_stats.json")
    cq = [r for r in load(f"{RS}/chessq_{name}_v2r2.json") if r["scenario"] == "verified" and r["detected"]]
    cqa = [r for r in load(f"{RS}/chessq_{name}_v2r2.json") if r["scenario"] == "auto"]
    sq = lambda rs: 100 * np.mean([(np.array(r["pred_auto"]) == np.array(r["y"])).sum() / 64 if r["detected"] else 0 for r in rs])  # noqa: E731
    ex = lambda rs: sum(r["detected"] and (np.array(r["pred_auto"]) == np.array(r["y"])).all() for r in rs)  # noqa: E731
    kc = X[ktag]["king_called"]
    kk = 100 * kc["K"] / sum(kc.values())
    kev = K.get(f"{ktag}|cons|all259", {})
    rows.append([lab, f"{vt['squares']:.2f} / {vt['exact']:.1f}", f"{100 * cr['acc_gt']:.1f} / {100 * cr['all64_gt']:.1f}", f"{sq(cqa):.1f} / {ex(cqa)}", f"{sq(cq):.1f} / {ex(cq)}", f"{fe['all']['squares']:.1f} / {fe['all']['exact']}", f"{fe['65-91']['exact']} / {fe['65-91']['colour']:.1f} / {fe['65-91']['type']:.1f}", f"{kk:.1f}%", kev.get("move", {}).get("a_known_source_exact", "-").split(" (")[0], kev.get("move", {}).get("b_no_prior_exact", "-").split(" (")[0]])
hdr = ["model", "video test sq/exact", "ChessReD sq/exact", "ChessQ auto sq/exact", "ChessQ verified sq/exact", "Fenit sq/exact", "Fenit 65-91: exact/colour/type", "Kripner king=K", "move (a)", "move (b)"]
print("| " + " | ".join(hdr) + " |\n|" + "---|" * len(hdr))
for r in rows:
    print("| " + " | ".join(r) + " |")
L.OUT = "results/pieces/real/overhead/feh"
import matplotlib.pyplot as plt  # noqa: E402

fig = L.new("F run: elevation-scaled crop + samryan18 overhead data vs the multiset model")
ax = fig.add_axes([0.01, 0.05, 0.98, 0.8])
ax.axis("off")
t = ax.table(cellText=rows, colLabels=[h.replace(": ", ":\n").replace(" sq/", "\nsq/") for h in hdr], cellLoc="center", loc="upper center")
t.auto_set_font_size(False)
t.set_fontsize(11)
t.scale(1, 3)
L.slide("08-01_F_run", fig, "F run: the same recipe plus samryan18's overhead photos and the elevation-scaled upright crop, scored on every set plus the overhead cases (Kripner king called K, Fenit 65-91 degrees). See RESULTS.md for paired CIs and the stated confounds (one seed; crop, data and weighting changed together).")
