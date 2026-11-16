"""Overview (first) and final (last) slides of the stress-test deck."""
import os
import sys
import textwrap

sys.path[:0] = [os.path.dirname(os.path.abspath(__file__))]
import deck_lib as L

rows = [
    ("T1  unseen sets\n(ChessQ, 50 photos)", "Does the ChessReD model work on 15 new sets?", "Corners found automatically on 18/50 photos. With right corners: 79.6% squares (ViT-S 89.6%), 0/18 exact boards. Fully automatic: 41.5% / 47.7%.", "Board finding is the bigger gap; classifier second"),
    ("T2  backbone", "ResNet-18 vs pretrained DINOv2 ViT-S", "ViT-S fine-tuned: +6.9 pts on ChessQ (paired CI 4.3-9.7), +16 pts exact on held-out high angles; in-distribution same. Frozen ViT: 57% / far worse.", "Use a fine-tuned ViT; never frozen"),
    ("T3  crop shape", "Tight vs headroom vs upright, by elevation", "Tight worse (Fenit -2.1 pts). Upright best: ChessReD exact 94.1 vs 90.5 (+3.6, CI 1.0-6.5); Fenit 13 vs 3 exact boards.", "Keep headroom, prefer upright"),
    ("T4  corner error", "How precise must the corners be?", "0.1 sq: 90% exact; 0.25 sq: 20%; 0.5 sq: 0.3%. Our detector: median 0.23 sq. Lattice refinement: 20% -> 69% exact at 0.25 sq.", "Sub-square refinement + validator needed"),
    ("T5  Fenit\n(122 photos, incl. overhead)", "New board/set, 27-83 deg elevation", "Occupancy 99%, colour 99.8-100%, but type 62-87% (K/Q/N worst, overhead worst). 0 exact (BASE), 13 (upright).", "Type errors dominate; overhead is hardest"),
    ("T6  hidden squares", "Behind tall pieces, low angles", "99.56% vs 99.91% overall; below 30 deg: 97.5% vs 99.8% (24 photos).", "Small effect, only at low elevation"),
]
fig = L.new("Stress tests of corners -> homography -> per-square classifier")
ax = fig.add_axes([0.01, 0.02, 0.98, 0.86])
ax.axis("off")
t = ax.table(cellText=[[textwrap.fill(c, w) for c, w in zip(r, (20, 26, 62, 26), strict=True)] for r in rows], colLabels=["test", "question", "result (GT corners unless stated; one seed)", "verdict"], cellLoc="left", colLoc="left", colWidths=[0.15, 0.2, 0.46, 0.19], loc="upper center")
t.auto_set_font_size(False)
t.set_fontsize(13)
t.scale(1, 6.6)
for (r, c), cell in t.get_celld().items():
    cell.set_edgecolor("#bbb")
    if r == 0:
        cell.set_facecolor("#e9eef5")
        cell.set_text_props(weight="bold")
    cell.get_text().set_wrap(True)
L.slide("01-01_overview", fig, """Overview of the six stress tests. Headline: occupancy and colour generalise; board finding (corner precision and robustness) and piece type on unseen pieces do not yet. With right corners a fine-tuned ViT-S gets 90% of squares on 18 unseen-set ChessQ photos and 0 exact boards; the corner finder succeeds on only 18 of 50 of them. Slides: 02 T1 (6 slides), 03 T2, 04 T3, 05 T4/T4b, 06 T5, 07 T6, 08 conclusions. Photo-derived images in this deck are not committed (CC BY-NC(-SA) test sets).""")
fig = L.new("What this means for the per-square + ViT plan")
txt = """KEEP
  - Per-square classification on a rectified board: occupancy 99%+ and colour 99.8-100% on unseen boards at every elevation (T5; ChessQ was not scored for occupancy separately).
  - Fine-tuned pretrained ViT-S (DINOv2) as the backbone: +7 pts on unseen sets, +16 pts exact boards on unseen high angles (T2). Frozen features: no.
  - A crop with headroom (tight loses 2 pts on unseen); the upright crop (rotated to each square's projected vertical) is the best shape (T3).

FIX BEFORE TRUSTING EXACT BOARDS
  1. Corners: the classifier tolerates ~0.1 square (T4); our detector is at 0.23 (ChessReD) and fails outright on 64% of ChessQ photos (style, wide borders, crop, markers).
     Add lattice refinement (20% -> 69% exact at 0.25 sq) with a validator (13 of 31 ChessQ candidates were wrong sub-lattices), train with corner jitter up to 0.25-0.5 sq, and
     multi-scale detection. Annotate precise corners for new sets (hand reading to +-0.3 sq is useless for scoring, we saw 40% on those photos).
  2. Piece type on unseen sets (Fenit: type 62-87%; kings, queens, knights worst; overhead worst): the multi-set dataset must cover many piece styles, with all elevations.
  3. Low cameras (< 30 deg): squares behind tall pieces lose ~2 pts (T6) and exact boards drop to 58-71% (T3): prefer 35-50 deg, or fuse two views.

DATASET (the big multi-set build): many boards and sets, precise corners, balanced elevation 20-90 deg, report exact boards and per-set numbers with CIs.
Limits of these tests: one seed per arm; ChessQ 18 usable photos; Fenit is one board and one set; ChessReD is at ceiling; ViT-B not run."""
txt = "\n".join(textwrap.fill(ln, 118, subsequent_indent="      ") if ln.startswith(("  -", "  1", "  2", "  3")) else ln for ln in txt.replace("\n     ", " ").split("\n"))
fig.text(0.03, 0.9, txt, fontsize=16, va="top", family="DejaVu Sans", linespacing=1.5)
L.slide("08-01_what_this_means", fig, """Conclusion: the per-square + fine-tuned-ViT plan is sound for occupancy, colour and (with upright, headroom crops) piece type on in-distribution data; it is not yet a system that gets exact boards on unseen sets, because board finding is precise to only ~0.23 square and fails on many styles, and piece type on unseen sets is weak. Priorities for the dataset: corner precision and style diversity first, piece-style and elevation coverage second.""")
