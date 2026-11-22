# ruff: noqa: SIM115
"""feh deck of the YOLO11 results: results/pieces/yolo/feh/NN_name.png + captions/NN_name.txt (gitignored: shows YouTube frames). Slide 00 is the overview.
  python deck.py --tag s     (reads OUT/scores_<tag>.json, kripner_<tag>.json, speed.json, OUT/qa, runs; slides whose inputs are missing are skipped)"""
import argparse
import csv
import json
import os
import shutil
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ycommon as Y  # noqa: E402

FEH = f"{Y.OUT}/feh"
C = {"vit": "#7a7a7a", "a": "#1b6ca8", "b": "#d9541e"}
LAB = {"vit": "ViT-S pipeline (baseline)", "a": "YOLO-detect, same corners (a)", "b": "fully YOLO: pose + refine + detect (b)"}
SETNAMES = {"video_test": "held-out videos (1,906 validated)", "video_all_yunker": "Yunker test, all fetched", "video_all_chessflow": "ChessFlow test, all fetched", "chessred_test": "ChessReD test (306)", "fenit": "Fenit (299)", "fenit_auto": "Fenit, auto corners (299)", "chessred_test_auto": "ChessReD test, auto corners (306)",
            "chessq_ver30": "ChessQ verified corners (30)", "chessq_auto50": "ChessQ fully automatic (50)"}
n_slide = [0]


def save(fig, name, caption):
    os.makedirs(f"{FEH}/captions", exist_ok=True)
    stem = f"{n_slide[0]:02d}_{name}"
    fig.savefig(f"{FEH}/{stem}.png", dpi=110, bbox_inches="tight")
    plt.close(fig)
    open(f"{FEH}/captions/{stem}.txt", "w").write(caption.strip() + "\n")
    n_slide[0] += 1


def text_slide(name, title, lines, caption):
    fig = plt.figure(figsize=(13, 7.5))
    fig.text(0.04, 0.94, title, fontsize=20, weight="bold", va="top")
    fs = min(12.5, 880 / (0.6 * max(len(x) for x in lines)))
    fig.text(0.04, 0.86, "\n".join(lines), fontsize=fs, va="top", family="monospace")
    save(fig, name, caption)


def image_slide(name, path, caption, title=None):
    im = plt.imread(path)
    fig = plt.figure(figsize=(14, 8.2 if im.shape[0] / im.shape[1] > 0.5 else 5.6))
    ax = fig.add_axes([0, 0, 1, 0.95 if title else 1])
    ax.imshow(im)
    ax.axis("off")
    if title:
        fig.text(0.5, 0.97, title, ha="center", fontsize=14, weight="bold")
    save(fig, name, caption)


def g(d, *ks, default=None):
    for k in ks:
        if not isinstance(d, dict) or k not in d:
            return default
        d = d[k]
    return d


def fmt(s):
    return "-" if not s else f"{s['squares']:.1f} / {s['pieces']:.1f} / {s['exact']:.1f}"


def main(tag):
    import glob

    sc, sets = None, {}
    for f in sorted(glob.glob(f"{Y.OUT}/scores_{tag}.json") + glob.glob(f"{Y.OUT}/scores_{tag}__*.json")):
        part = json.load(open(f))
        sc = sc or part
        sets.update(part["sets"])
    groups = {}  # group name -> report dict
    for sname, res in sets.items():
        for k, v in res.items():
            if isinstance(v, dict) and "yolo_a" in v:
                groups[k] = v
    for v in groups.values():  # headline "b" = pose-1 corners + the project's lattice refinement (raw pose kept as b_raw)
        v["yolo_b_raw"] = v["yolo_b"]
        if "yolo_b_refined" in v:
            v["yolo_b"] = v["yolo_b_refined"]
        if "paired_br_vs_vit" in v:
            v["paired_b_vs_vit"] = v["paired_br_vs_vit"]
    order = [k for k in SETNAMES if k in groups]
    # --- headline table
    rows = []
    for k in order:
        v = groups[k]
        rows.append([SETNAMES[k], str(g(v, "yolo_a", "all", "n")), fmt(g(v, "vit", "all")), fmt(g(v, "yolo_a", "all")), fmt(g(v, "yolo_b", "all")), fmt(g(v, "yolo_b_raw", "all"))])
    if "kripner" in sets:
        pass
    fig, ax = plt.subplots(figsize=(13, 0.55 * len(rows) + 1.6))
    ax.axis("off")
    t = ax.table(cellText=rows, colLabels=["test set", "n", "ViT-S\nsquares / pieces / exact %", "YOLO-detect, same corners (a)", "fully YOLO,\npose + lattice refine (b)", "fully YOLO,\nraw pose corners"], loc="center", cellLoc="center")
    t.auto_set_font_size(False)
    t.set_fontsize(10.5)
    t.scale(1, 1.8)
    ax.set_title("Headline: squares right / occupied-squares (pieces) right / boards fully right, percent", fontsize=13)
    headline_fig = (fig, "headline")
    # --- overview slide (first)
    ov = [f"YOLO11 as a base, scored on every test set against the multiset ViT-S pipeline (one seed each, confidence threshold {sc['thr']} chosen on validation).",
          "", "Models: yolo11s-pose (board: 4 corners + orientation) and yolo11s detect (12 piece classes, boxes from a documented cylinder rule).",
          "Variants:  (a) YOLO-detect on the SAME corners as the ViT-S   (b) fully YOLO (pose corners + orientation, lattice refinement, then detect; b-raw = without refinement).", "", "squares / pieces / exact boards (%):"]
    for r in rows:
        ov.append(f"  {r[0][:38]:38s} ViT-S {r[2]:>20s}   a {r[3]:>20s}   b {r[4]:>20s}   b-raw {r[5]:>20s}")
    ov += ["", "Bottom line: YOLO wins in-domain (held-out videos +5.7 points of fully right boards, ChessReD +5.2) and is about 9x faster (29 ms vs 256 ms per board),", "but the ViT-S generalises far better to unseen sets (Fenit and ChessQ: YOLO is 14-16 points worse on fully right boards, fully-YOLO with pose-1 reads 0% of ChessQ boards).", "", "Slides: box rule QA, training, corners, headline table, accuracy by elevation / azimuth, per class, paired deltas,", "published baselines, Kripner robot frames, speed, fit checks.", "Confounds: samryan18 is in the YOLO train split but not the ViT-S one; one seed; labels of the piece boxes are rule-derived."]
    n_slide[0] = 0
    text_slide("overview", "YOLO11 vs ViT-S: overview", ov, "Overview: what was trained and scored, with the headline numbers per test set (squares / pieces / boards fully right). The following slides give the box rule, training, corners, and each comparison.")
    # --- QA slides
    for i, n in enumerate(("sheet_00", "sheet_05", "sheet_03")):
        p = f"{Y.OUT}/qa/{n}.jpg"
        if os.path.exists(p):
            image_slide(f"box_rule_{i}", p, f"Piece-box rule on training images (labels, not model output): cylinder radius 0.35 square, heights P0.9 N1.2 B1.4 R1.05 Q1.65 K1.8 projected with the camera from the board homography. {n}.", "Box labels: cylinder projection")
    # --- training curves
    for nm in ("pose_s", "detect_s"):
        f = f"{Y.WORK}/runs/{nm}/results.csv"
        if os.path.exists(f):
            rows_ = list(csv.DictReader(open(f)))
            rows_ = [{k.strip(): v for k, v in r.items()} for r in rows_]
            fig, axs = plt.subplots(1, 2, figsize=(13, 4.5))
            ep = [int(float(r["epoch"])) for r in rows_]
            for k in rows_[0]:
                if k.startswith("train/") and "loss" in k:
                    axs[0].plot(ep, [float(r[k]) for r in rows_], label=k)
                if k.startswith("metrics/mAP50-95") or k.startswith("metrics/mAP50("):
                    axs[1].plot(ep, [float(r[k]) for r in rows_], label=k)
            axs[0].set_title(f"{nm}: training loss")
            axs[1].set_title(f"{nm}: validation mAP")
            for ax in axs:
                ax.legend(fontsize=7)
                ax.set_xlabel("epoch")
            save(fig, f"train_{nm}", f"Training curves of {nm} (validation = video val + ChessReD val; the mAP is against rule-derived boxes / board keypoints, not the final board accuracy).")
    # --- corners
    cs = {}
    for k in ("video_test", "chessred_test", "fenit", "chessq"):
        v = sets.get(k, {})
        c = v.get("corners") or v.get("corners_ver30")
        if c:
            cs[k] = c
    if cs:
        fig, axs = plt.subplots(1, 2, figsize=(13, 4.8))
        for ax, key, ttl in ((axs[0], "orientation_free", "without orientation (best of 4 rolls)"), (axs[1], "oriented", "with orientation (a1,h1,h8,a8 exact)")):
            x = np.arange(len(cs))
            for j, th in enumerate(("le0.1", "le0.25", "le0.5")):
                ax.bar(x + (j - 1) * 0.26, [cs[k][key][th] for k in cs], 0.26, label=f"error <= {th[2:]} square")
            ax.set_xticks(x)
            ax.set_xticklabels([f"{k}\n(n={cs[k][key]['n']}, no board {cs[k][key]['no_board']})" for k in cs], fontsize=8)
            ax.set_ylim(0, 105)
            ax.set_title("YOLO-pose corners " + ttl)
            ax.set_ylabel("% of boards")
            ax.legend(fontsize=8)
        bn = json.load(open("results/pieces/multiset/corners_r2.json")) if os.path.exists("results/pieces/multiset/corners_r2.json") else {}
        txt = "BoardNet round 2 + refinement (orientation-free): " + "; ".join(f"{k}: <=0.1 {100 * v['le0.1']:.0f}%, <=0.25 {100 * v['le0.25']:.0f}%, <=0.5 {100 * v['le0.5']:.0f}%, fail {100 * v['fail_rate']:.1f}%" for k, v in bn.items())
        fig.text(0.5, -0.04, txt, ha="center", fontsize=9)
        save(fig, "corners", "Board corners: YOLO-pose against ground truth, with and without the orientation requirement. BoardNet round 2 figures (orientation-free only; it has no orientation output) are under the plots for Fenit and the 30 verified ChessQ photos.")
    # --- headline slide
    save(headline_fig[0], "headline_table", "Headline table. Variant (a) isolates the piece model (same corners as the ViT-S); (b) is the fully YOLO pipeline with YOLO-pose corners and orientation. Boards where no board is found count as failures. CIs are in the JSON and on the per-set slides.")
    # --- per-bin plots
    for key, ttl, fn in (("elev", "elevation (deg; 90 = straight down)", "by_elevation"), ("az", "azimuth offset from side-on, folded (deg)", "by_azimuth")):
        fig, axs = plt.subplots(1, len(order), figsize=(3.4 * len(order), 3.9), sharey=True)
        axs = np.atleast_1d(axs)
        for ax, k in zip(axs, order):
            v = groups[k]
            bins = list(g(v, "yolo_a", key, default={}))
            for tag_, src in (("vit", "vit"), ("a", "yolo_a"), ("b", "yolo_b")):
                d = g(v, src, key, default={})
                xs = [i for i, b in enumerate(bins) if b in d]
                ys = [d[b]["pieces"] for b in bins if b in d]
                lo = [d[b]["pieces"] - d[b]["pieces_ci"][0] for b in bins if b in d]
                hi = [d[b]["pieces_ci"][1] - d[b]["pieces"] for b in bins if b in d]
                if xs:
                    ax.errorbar(np.array(xs) + {"vit": -0.08, "a": 0, "b": 0.08}[tag_], ys, yerr=[lo, hi], marker="o", ms=4, lw=1.2, capsize=2, color=C[tag_], label=LAB[tag_])
            ax.set_xticks(range(len(bins)))
            ax.set_xticklabels([f"{b}\nn={g(v, 'yolo_a', key, b, 'n')}" for b in bins], fontsize=7)
            ax.set_title(SETNAMES[k], fontsize=8)
            ax.set_xlabel(ttl, fontsize=8)
        axs[0].set_ylabel("occupied squares read right, % (95% CI)")
        axs[0].legend(fontsize=6, loc="lower left")
        save(fig, fn, f"Pieces right (occupied squares) by {ttl}, with 95% bootstrap CIs, all sets, ViT-S vs YOLO (a) and (b). Bins match the coordinator's angle study. Caution for the two all-fetched-frames sets: frames where the ViT-S pipeline found no board count as failures for it and for YOLO (a), and their elevation comes from the YOLO-pose corners, so the high-elevation bins there are mostly board-finding failures (n is small).")
    # --- per-class
    fig, axs = plt.subplots(1, len(order), figsize=(3.4 * len(order), 3.8), sharey=True)
    axs = np.atleast_1d(axs)
    for ax, k in zip(axs, order):
        v = groups[k]
        cl = [c for c in Y.NAMES[1:]]
        x = np.arange(12)
        for j, (tag_, src) in enumerate((("vit", "vit"), ("a", "yolo_a"), ("b", "yolo_b"))):
            pcs = g(v, src, "per_class")
            if pcs:
                ax.bar(x + (j - 1) * 0.27, [pcs[c]["recall"] for c in cl], 0.27, color=C[tag_], label=LAB[tag_])
        ax.set_xticks(x)
        ax.set_xticklabels(cl, fontsize=7)
        ax.set_title(SETNAMES[k], fontsize=8)
        ax.set_ylim(0, 102)
    axs[0].set_ylabel("recall %")
    axs[0].legend(fontsize=6, loc="lower left")
    save(fig, "per_class", "Per-class recall (white capitals, black lower case), every set. King/queen/bishop confusions are where the two pipelines differ most.")
    # --- paired deltas
    fig, ax = plt.subplots(figsize=(11, 0.55 * len(order) * 2 + 1.5))
    yy, labels = 0, []
    for k in order:
        for tag_, src in (("a", "paired_a_vs_vit"), ("b", "paired_b_vs_vit")):
            pr = g(groups[k], src)
            if not pr:
                continue
            for j, m in enumerate(("squares", "pieces", "exact")):
                d = pr[m]
                ax.errorbar(d["delta"], yy + j * 0.22, xerr=[[d["delta"] - d["ci"][0]], [d["ci"][1] - d["delta"]]], fmt="o", color=C[tag_], ms=4, capsize=2)
            labels.append((yy + 0.22, f"{SETNAMES[k][:30]} {tag_} (n={pr['n']})"))
            yy += 1
    ax.axvline(0, color="k", lw=0.8)
    ax.set_yticks([p for p, _ in labels])
    ax.set_yticklabels([l for _, l in labels], fontsize=7)
    ax.set_xlabel("YOLO minus ViT-S, percentage points (paired bootstrap 95% CI); within each row group bottom to top: squares, pieces, exact boards")
    save(fig, "paired_delta", "Paired differences YOLO minus ViT-S on the same photos (blue: same corners; orange: fully YOLO). Right of 0 = YOLO better.")
    # --- published baselines: ChessQ and ChessReD
    q = g(groups, "chessq_auto50")
    if q:
        fig, axs = plt.subplots(1, 2, figsize=(12, 4.3), sharey=True)
        names = ["paper_large", "v4_lite", "v4_large", "ViT-S auto", "YOLO fully auto (b)", "YOLO-detect on ViT-S corners (a)"]
        sq = [83.4, 94.9, 96.8, g(q, "vit", "all", "squares"), g(q, "yolo_b", "all", "squares"), g(q, "yolo_a", "all", "squares")]
        ex = [18, 30, 52, g(q, "vit", "all", "exact"), g(q, "yolo_b", "all", "exact"), g(q, "yolo_a", "all", "exact")]
        cols = ["#bbbbbb"] * 3 + [C["vit"], C["b"], C["a"]]
        for ax, vals, ttl in ((axs[0], sq, "squares right %"), (axs[1], ex, "boards fully right %")):
            ax.barh(names, vals, color=cols)
            for i_, v_ in enumerate(vals):
                ax.text(v_ + 0.5, i_, f"{v_:.1f}", va="center", fontsize=8)
            ax.set_title("ChessQ, 50 photos, fully automatic: " + ttl, fontsize=9)
        save(fig, "published_chessq", "ChessQ fully automatic against the published models (paper_large 83.4/18, v4_lite 94.9/30, v4_large 96.8/52 from the ChessQ benchmark) and our pipelines. Failures (no board) count as 0 squares.")
    r = g(groups, "chessred_test")
    if r:
        fig, ax = plt.subplots(figsize=(10, 3.8))
        names = ["Chesscog (paper)", "ResNeXt-101 (ChessReD paper)", "ViT-S (ours, GT corners)", "YOLO-detect (a, GT corners)", "fully YOLO (b)"]
        # paper: 15.26% boards with no mistakes, 3.40 mean incorrect squares (94.7% squares); Chesscog 2.30%, 42.87
        sqv = [100 - 100 * 42.87 / 64, 100 - 100 * 3.40 / 64, g(r, "vit", "all", "squares"), g(r, "yolo_a", "all", "squares"), g(r, "yolo_b", "all", "squares")]
        exv = [2.30, 15.26, g(r, "vit", "all", "exact"), g(r, "yolo_a", "all", "exact"), g(r, "yolo_b", "all", "exact")]
        ax.barh(names, exv, color=["#bbbbbb", "#bbbbbb", C["vit"], C["a"], C["b"]])
        for i_, (e_, s_) in enumerate(zip(exv, sqv)):
            ax.text(e_ + 0.5, i_, f"{e_:.1f}% boards ({s_:.1f}% squares)", va="center", fontsize=8)
        ax.set_xlim(0, 110)
        ax.set_title("ChessReD end-to-end: boards fully right % (paper Table 3; paper uses its own ChessReD test split, ours is the 306-photo ChessReD2K test)", fontsize=8)
        save(fig, "published_chessred", "ChessReD against the ChessReD paper (Masouris and van Gemert 2023, arXiv 2310.04086, Table 3): ResNeXt-101 end-to-end 3.40 mean incorrect squares and 15.26% boards with no mistakes; Chesscog 42.87 and 2.30%. Different test split (paper: full ChessReD test; ours: ChessReD2K test with GT corners for a, YOLO-pose for b), so indicative only.")
    # --- fit checks
    fit = [(k, sets[k]) for k in ("video_train_fit", "chessred_train", "video_val", "chessred_val") if k in sets]
    if fit:
        lines = ["TRAINED ON (fit checks, not test results): squares / pieces / exact %, YOLO a (GT corners) and b", ""]
        for k, v in fit:
            for gk, gv in v.items():
                if isinstance(gv, dict) and "yolo_a" in gv:
                    lines.append(f"{gk:20s} n={g(gv, 'yolo_a', 'all', 'n'):5d}  a {fmt(g(gv, 'yolo_a', 'all'))}   b {fmt(g(gv, 'yolo_b', 'all'))}")
                    for sk, sv in (("elev", "yolo_a"),):
                        pass
        lines += ["", "chessred_val and video_val are the validation sets (also used to choose the confidence threshold)."]
        text_slide("fit_checks", "Fit checks (training and validation data)", lines, "Fit checks: how well the models read the data they were trained on (and the validation sets). Compare with the test numbers to see over-fitting.")
    # --- Kripner
    kf = f"{Y.OUT}/kripner_{tag}.json"
    if os.path.exists(kf):
        kr = json.load(open(kf))
        lines = ["Kripner real SO-101 overhead camera (board centre ~57 deg elevation, ~29 deg off side-on), 259 episodes, fixed-camera A1 hint in all variants", ""]
        for k, v in kr.items():
            if "|" in k and k.split("|")[0] in ("yolo", "vits") and isinstance(v, dict) and "move" in v:
                lines.append(f"{k}: files a-f king found {g(v, 'a-f', 'king_called_occupied')} called K {g(v, 'a-f', 'king_type_recall')}")
                lines.append(f"      files g-h king found {g(v, 'g-h', 'king_called_occupied')} called K {g(v, 'g-h', 'king_type_recall')}")
                lines.append(f"      move: known source {g(v, 'move', 'a_known_source_exact')} | no prior {g(v, 'move', 'b_no_prior_exact')}")
        for k, v in kr.items():
            if k.startswith(("king_called", "mid_")):
                lines.append(f"{k}: {v}")
        text_slide("kripner", "Kripner robot frames: king found / called K, moves", lines, "Kripner robot overhead camera: king found, king called K (type), and move reading, files a-f and g-h (arm parking area) separately. yolo|cons = YOLO-detect on the same fixed corners as the ViT-S; yolo|frame = YOLO-pose corners per frame. Not a steep angle: ~57 deg elevation; resolution, small wooden king and fisheye are the likelier factors.")
    # --- speed + accuracy-vs-speed
    sf = f"{Y.OUT}/speed.json"
    if os.path.exists(sf):
        sp = json.load(open(sf))
        lines = [sp["note"], ""]
        for m in ("pose", "detect"):
            d = sp[m]
            lines.append(f"{m}: {d['params_M']} M params, {d['disk_MB']} MB on disk")
            for k, v in d.items():
                if isinstance(v, dict):
                    lines.append(f"   {k:28s} {v['ms_median']:8.1f} ms (p90 {v['ms_p90']:.1f})  {v['fps']:7.1f} FPS" + (f"  peak VRAM {v['peak_vram_MB']} MB" if "peak_vram_MB" in v else ""))
        lines.append(f"decoder (CPU): {sp['decoder_cpu']['ms_median']} ms; fully YOLO pipeline GPU fp16 {sp['pipeline_yolo_gpu_fp16_ms_median']} ms, CPU {sp['pipeline_yolo_cpu_ms_median']} ms")
        vp = sp["vit_pipeline"]
        lines.append(f"ViT-S pipeline: BoardNet+refine {vp['boardnet_multiscale_refine_gpu']['ms_median']} ms + ViT-S {vp['vits_rectify_gpu']['ms_median']} ms = {vp['total_gpu_ms_median']} ms GPU; params {vp['boardnet_params_M']}M + {vp['vits_params_M']}M, {vp['disk_MB']} MB, peak VRAM {vp['peak_vram_MB']} MB")
        text_slide("speed", "Speed and deployability on this laptop", lines, "Latency, throughput, size and VRAM of the YOLO models and of the ViT-S pipeline (shared GPU, clocks not fixed; median of >= 100 runs after warm-up).")
        vms = vp["vits_rectify_gpu"]["ms_median"]  # ViT-S per-board classifier only (corners given)
        bms = vp["boardnet_multiscale_refine_gpu"]["ms_median"]
        dms = sp["detect"]["gpu_fp16_640"]["ms_median"] + sp["decoder_cpu"]["ms_median"]  # YOLO detect + decoder (corners given)
        full_y = sp["pipeline_yolo_gpu_fp16_ms_median"] + g(sp, "lattice_refine_cpu", "refine_cpu_ms_median", default=0)
        fig, axs = plt.subplots(1, 3, figsize=(16, 5.2))
        def pt(ax, x, y, nm, col, mk, filled=True, dy=6):
            ax.scatter(x, y, s=110, c=col if filled else "none", edgecolors=col, linewidths=2, marker=mk)
            ax.annotate(nm, (x, y), textcoords="offset points", xytext=(-8 if x > 120 else 8, dy), fontsize=8, ha="right" if x > 120 else "left")
        ax = axs[0]
        for nm, ms, key, col, mk in (("ViT-S (classifier, given corners)", vms, "vit", C["vit"], "o"), ("YOLO-detect (a, given corners)", dms, "yolo_a", C["a"], "s")):
            v = g(groups, "video_test", key, "all", "exact")
            if v is not None:
                pt(ax, ms, v, nm, col, mk)
        ax.set_title("held-out videos (1,906, validated corners)\nboards fully right %", fontsize=10)
        ax = axs[1]
        q = g(groups, "chessq_auto50")
        if q:
            for nm, ms, key, col, mk in (("ViT-S full pipeline", bms + vms, "vit", C["vit"], "o"), ("YOLO fully automatic (b)", full_y, "yolo_b", C["b"], "s"), ("YOLO-detect on ViT-S corners (a)", bms + dms, "yolo_a", C["a"], "^")):
                pt(ax, ms, g(q, key, "all", "exact"), nm + " exact", col, mk, True, 6)
                pt(ax, ms, g(q, key, "all", "squares"), nm + " squares", col, mk, False, -12)
            for yv, nm in ((18, "paper_large exact 18"), (30, "v4_lite exact 30"), (83.4, "paper_large squares 83.4"), (94.9, "v4_lite squares 94.9")):
                ax.axhline(yv, color="#bbbbbb", ls=":", lw=1)
                ax.text(13, yv + 0.8, nm + " (published; latency unknown)", fontsize=7, color="#888888")
        ax.set_title("ChessQ fully automatic (50 photos)\nfilled = boards fully right %, hollow = squares right %", fontsize=10)
        ax = axs[2]
        for nm, ms, key, col, mk in (("ViT-S (classifier, GT corners)", vms, "vit", C["vit"], "o"), ("YOLO-detect (a, GT corners)", dms, "yolo_a", C["a"], "s")):
            v = g(groups, "fenit", key, "all", "exact")
            if v is not None:
                pt(ax, ms, v, nm, col, mk)
        ax.set_title("Fenit (299, GT corners; unseen wooden sets)\nboards fully right %", fontsize=10)
        for ax in axs:
            ax.set_xscale("log")
            ax.set_xlim(12, 450)
            ax.set_xticks([20, 50, 100, 200, 400])
            ax.set_xticklabels(["20", "50", "100", "200", "400"])
            ax.minorticks_off()
            ax.set_ylim(0, 105)
            ax.set_xlabel("latency per board, ms (GPU, batch 1, log)")
            ax.grid(alpha=0.25)
        axs[0].set_ylabel("accuracy, %")
        save(fig, "benchmark_accuracy_speed", "Accuracy against latency, three views. YOLO wins in-domain (held-out videos: 68.2% vs 62.5% boards fully right) and is about 9x faster end to end (29 ms vs 256 ms; with corners given 21 ms vs 55 ms), but the ViT-S generalises far better to unseen sets: on Fenit and ChessQ it is 14-16 points ahead on fully right boards, and fully-YOLO (pose-1) reads 0% of ChessQ boards fully right. Published ChessQ models are shown as reference lines because their latency is not known to us. Latencies: shared RTX 4060 laptop GPU, median of 100 runs, clocks not fixed.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    main(ap.parse_args().tag)
