"""One closed-loop pick and place as an animated GIF: the wrist camera (what the controller sees; annotated when it found the board:
green board corners used, red cross its grasp point, yellow ring its piece estimate, white dot the true piece) next to a fixed side
view (never seen by the controller), at every look and at the grasp's own moments (jaw closed, lift check, release). Runs made with
sim_pick.py --side_frames 1; older runs (no side view) give the wrist camera alone.

  python gif_episode.py RUN EP OUT.gif [--cond loop] [--width 560] [--ms 800]
"""
import argparse
import glob
import json
import os

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

NAMES = {"hover": "hover", "d65_": "descent 65 mm", "d45_": "descent 45 mm", "pre": "pre-grasp", "final": "grasp height",
         "final_chk": "grasp height, check", "rhover": "retry: hover", "lift": "lift check", "closed": "jaw closed", "closed2": "jaw closed again: pad at the piece",
         "reopened": "re-opened: the first close measured the push", "narrow": "jaw narrowed before the step-in",
         "step": "step-in: the fixed pad comes to the piece", "nadir": "look from above", "hover_r": "hover: jaw re-planned",
         "phover_r": "carry: aim moved off a neighbour",
         "released": "jaw opened", "away": "jaw opened, moving off", "phover": "carry: over the target", "pd65_": "place: 65 mm",
         "pd45_": "place: 45 mm", "ppre": "place: pre-release", "pfinal": "place: release height", "post": "after release: read the piece"}


def stage(tag):
    for k in sorted(NAMES, key=len, reverse=True):
        if tag.startswith(k):
            return NAMES[k]
    return tag


def font(size):
    import matplotlib
    mpl = os.path.join(matplotlib.get_data_path(), "fonts", "ttf", "DejaVuSans.ttf")      # shipped with matplotlib: no system fonts needed
    for f in (mpl, "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/System/Library/Fonts/Helvetica.ttc"):
        if os.path.exists(f):
            return ImageFont.truetype(f, size)
    return ImageFont.load_default()


def load(path, width):
    im = cv2.imread(path)
    if im is None:
        return None
    im = cv2.cvtColor(im, cv2.COLOR_BGR2RGB)
    h = int(im.shape[0] * width / im.shape[1])
    return Image.fromarray(cv2.resize(im, (width, h), interpolation=cv2.INTER_AREA))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("ep", type=int)
    ap.add_argument("out")
    ap.add_argument("--cond", default="loop")
    ap.add_argument("--width", type=int, default=560)
    ap.add_argument("--ms", type=int, default=800)
    a = ap.parse_args()
    r = next(json.loads(l) for l in open(os.path.join(a.run, "episodes.jsonl")) if l.strip() and json.loads(l)["episode"] == a.ep
             and json.loads(l)["cond"] == a.cond)
    ep_dir = os.path.join(a.run, f"ep{a.ep:03d}")
    f_big, f_small = font(24), font(18)
    shots = r.get("shots") or []
    if not shots:                                # an older run: the looks, wrist camera only
        for x in r["log"]:
            f = [p for p in glob.glob(os.path.join(ep_dir, "img", f"{a.cond}_*_{x['tag']}.jpg")) if "_ann" not in p and "_side" not in p]
            if f:
                shots.append({"kind": "look", "tag": x["tag"], "wrist": os.path.relpath(f[0], ep_dir)})
    frames = []
    closed = False
    redo = (r.get("place") or {}).get("redo")            # the piece was read too far from the aim after the release: a second pick
    seen_post = again = False
    for sh in shots:
        tag = sh["tag"]
        if redo and seen_post and not again and not tag.startswith("post") and frames:
            again = True
            note = frames[-1].copy()
            dn = ImageDraw.Draw(note)
            dn.rectangle((0, 0, note.size[0], 44), fill=(25, 25, 25))
            dn.text((14, 10), f"read {redo['seen_off_aim_mm']:.1f} mm from the aim after the release: picked up and put down again",
                    fill=(255, 255, 255), font=f_small)
            frames += [note, note]
        seen_post = seen_post or tag.startswith("post")
        closed = (closed or tag in ("closed", "closed2")) and tag not in ("released", "away", "reopened")
        wp = os.path.join(ep_dir, sh["wrist"])
        ann = wp.replace(".jpg", "_ann.jpg")
        left = load(ann if os.path.exists(ann) else wp, a.width)
        right = load(os.path.join(ep_dir, sh["side"]), a.width) if sh.get("side") else None
        if left is None:
            continue
        w = a.width * (2 if right is not None else 1)
        h = left.size[1]
        bar = 70
        canvas = Image.new("RGB", (w, h + bar), (255, 255, 255))
        canvas.paste(left, (0, 0))
        if right is not None:
            canvas.paste(right, (a.width, 0))
        d = ImageDraw.Draw(canvas)
        line2 = []
        if "tcp_h_mm" in sh:
            line2.append(f"TCP {sh['tcp_h_mm']:.0f} mm above the board")
            if closed:
                line2.append(f"jaw reading {sh['gap_mm']:.1f} mm")
                line2.append(f"piece lifted {max(sh['lift_mm'], 0):.0f} mm")
            elif tag not in ("released", "away", "reopened") and not tag.startswith(("phover", "pd", "ppre", "pfinal", "post")):
                line2.append(f"true offset: {sh['u_mm']:+.1f} mm across the jaw, {sh['v_mm']:+.1f} mm along the pads")
        d.text((14, h + 6), ("again: " if again else "") + stage(tag), fill=(25, 25, 25), font=f_big)
        d.text((14, h + 40), "    ".join(line2), fill=(102, 102, 102), font=f_small)
        frames.append(canvas)
        if tag in ("closed", "closed2", "reopened", "lift"):    # the moments that decide the grasp stay on screen longer
            frames.append(canvas)
    g, pl = r["grasp"], r["place"]
    end = frames[-1].copy()
    d = ImageDraw.Draw(end)
    msg = ("held" if g["ok"] else ", ".join(g["why"])) + (f" after {g['tries']} tries" if g.get("tries", 1) > 1 else "")
    if pl and np.isfinite(pl.get("dist_mm", np.nan)):
        msg += f";  placed {pl['dist_mm']:.1f} mm from the square centre" + ("" if pl.get("standing", True) else ", not standing")
        if redo and redo.get("first"):
            msg += f" (the first time {redo['first']['dist_mm']:.1f} mm)"
    d.rectangle((0, 0, end.size[0], 44), fill=(25, 25, 25))
    d.text((14, 10), msg, fill=(255, 255, 255), font=f_small)
    frames.append(end)
    durs = [a.ms] * (len(frames) - 1) + [a.ms * 4]
    frames[0].save(a.out, save_all=True, append_images=frames[1:], duration=durs, loop=0, optimize=True)
    print(a.out, len(frames), "frames")


if __name__ == "__main__":
    main()
