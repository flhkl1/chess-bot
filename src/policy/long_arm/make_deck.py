#!/usr/bin/env python3
"""feh deck for the longer-arm retrain: python src/policy/long_arm/make_deck.py  (writes results/pi05_extended/feh/*.png + captions/*.txt).
Slides: overview, demo frames, the overhead view of the long-arm 57 mm configs, the reach table. Eval and training-curve slides are added
when results/pi05_extended/eval.json / curves.json exist (written after the Colab run)."""
import json
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

R = Path("results/pi05_extended")
F = R / "feh"
(F / "captions").mkdir(parents=True, exist_ok=True)
W, H = 1600, 900
font = lambda s: ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", s)  # noqa: E731
slides = []


def text_slide(name, title, lines, caption):
    im = Image.new("RGB", (W, H), "white")
    d = ImageDraw.Draw(im)
    d.text((60, 50), title, fill="black", font=font(44))
    y = 150
    for ln in lines:
        d.text((80, y), ln, fill=(30, 30, 30), font=font(30))
        y += 58
    slides.append((name, im, caption))


def image_slide(name, path, title, caption):
    im = Image.new("RGB", (W, H), "white")
    d = ImageDraw.Draw(im)
    d.text((40, 20), title, fill="black", font=font(34))
    src = Image.open(path).convert("RGB")
    src.thumbnail((W - 80, H - 100))
    im.paste(src, ((W - src.width) // 2, 90))
    slides.append((name, im, caption))


text_slide("01_overview", "pi0.5 retrain for a longer SO-101 arm (issue #39)", [
    "Goal: retrain the king-move policy for the longer arm.",
    "Stock policy pi05_king_reach_v1: trained on the stock SO-101 in Kripner's twin.",
    "Pipeline test (done): 165/185 mm arm, 30.9 mm board, 100 sim demos, same cameras/format.",
    "Final config (generator ready): +140/+150 mm arm, 57 mm squares, border 15-51 mm, base at border+50.",
    "Colab: fine-tune from v1, GPU-adaptive (A100 / L4 presets), eval vs the stock policy on the stock arm.",
    "Status: validation run blocked on the Hugging Face PaliGemma licence (see PR #40).",
], "Overview of the longer-arm retrain: what was built, what runs next, and the one blocker. Details in RESULTS.md and PR #40.")
for e in (0, 5, 9):
    p = R / f"demo_frames_ep{e}.png"
    if p.exists():
        image_slide(f"02_demo_ep{e}", p, f"Sim demo {e} on the +50/+50 test arm (removed 2026-12-03): overhead | wrist, 6 frames",
                    f"Pipeline-test demo {e} (165/185 mm arm, 30.9 mm board): for each frame the overhead view on the left and the wrist view on the right, start to end of the move.")
for e in (0, 3):
    p = R / f"long57_demo_frames_ep{e}.png"
    if p.exists():
        image_slide(f"02b_long57_ep{e}", p, f"Final config: long arm, 57 mm squares, 25 mm border, demo {e}",
                    f"Scripted expert on the FINAL configuration (arm +140/+150 mm, 57 mm squares with scaled pieces, 25 mm border, overhead camera from overhead_pose.py): overhead | wrist, start to end of the move. 6 of 8 test demos strict-good, all 8 placed.")
for b in (15, 25, 35, 51):
    p = R / f"overhead_long_57_b{b}.png"
    if p.exists():
        image_slide(f"03_overhead_b{b}", p, f"Overhead view, long arm (+150/+150), 57 mm squares, {b} mm border",
                    f"Sim overhead camera placed by overhead_pose.py for a 57 mm board with a {b} mm border and the long arm: the whole board and border are in frame (min 40 px per square). The arm is in its READY stance, which hides part of the near board.")
text_slide("04_reach", "Reach at 57 mm squares (king grasp height, tilt <= 15 deg, IK over all 64 squares)", [
    "The +50/+50 test arm (removed), base unchanged: 12-20 squares unreachable depending on board position.",
    "Long arm (+125/+125), border 24 mm: 0 unreachable at board centre y 0.30-0.36 m.",
    "Final long arm (+140/+150), lift clip -58 deg: 0 unreachable at borders 15, 25, 35 and 51 mm (base at border+50).",
    "Jaw: king base 38 mm, planned opening 46.7 mm, jaw maximum 108 mm: the gripper is not the limit.",
], "Reach check of the generator: the +50/+50 arm cannot do a 57 mm board; the +125 and +150 mm long arms can, for borders up to 50 mm.")
for extra, title in (("eval", "Closed-loop sim eval"), ("curves", "Training curves")):
    p = R / f"{extra}.png"
    if p.exists():
        image_slide(f"05_{extra}", p, title, f"{title} (see RESULTS.md).")
for name, im, cap in slides:
    im.save(F / f"{name}.png")
    (F / "captions" / f"{name}.txt").write_text(cap + "\n")
print(len(slides), "slides ->", F)
