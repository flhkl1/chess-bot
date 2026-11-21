"""Automatic white balance for the fixed cameras, with the board's light squares as the white reference.

2026-11-21: the overhead C920 sat at white_balance_temperature 2000 K (its minimum: everything blue/cyan) and the side
Sonix at 4600 K under green-tinted room light. A colour temperature only moves along blue <-> amber, so this does both:
  1. hardware: sweep the camera's white-balance temperature (auto white balance off) and keep the one that makes the
     light squares most neutral;
  2. software: per-channel gains that make the light squares exactly neutral grey at the same brightness (removes the
     green tint a temperature cannot).
Brightness first: the overhead camera had its gain at 255 (the maximum) and its light squares clipped at 255 in every
channel, and a clipped white can neither be balanced nor separate a white piece from a white square. So the overhead's
gain (C920 exposure steps are coarse) and the side camera's exposure (its gain is already 0) are set so the light
squares' brightest channel sits at TARGET; exposure and gain are then locked for silhouettes and the empty reference. The result goes to calib/camera_color.json; find_pieces.grab, yolo_pieces and the session cameras apply it.
After a change, retake the empty-board reference (find_pieces.py --save_empty).

  python ik_chess/real/white_balance.py            # measure + save (pieces on the board are fine: robust medians)
  python ik_chess/real/white_balance.py --check    # report the current cast only
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.config import Config  # noqa: E402

EXPOSURE = {"overhead": 156, "diagonal": 300}        # defaults until white_balance.py saved its own
TEMPS = (2800, 3300, 3800, 4300, 4800, 5300, 5800, 6500)
TARGET = 200                                          # light squares' brightest channel (of 255): headroom for glare
BRIGHTNESS = {"overhead": (cv2.CAP_PROP_GAIN, "gain", 0, 255), "diagonal": (cv2.CAP_PROP_EXPOSURE, "exposure", 20, 1000)}


def settings_path(cfg) -> Path:
    return Path(cfg.board_model).parent / "camera_color.json"


def load(cfg) -> dict:
    p = settings_path(cfg)
    return json.loads(p.read_text()) if p.exists() else {}


def apply_controls(cap, view, settings: dict):
    """Locked exposure / gain + manual white balance at the saved temperature (the C920 forgets them on reopen)."""
    st = settings.get(view, {})
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
    if st.get("exposure", EXPOSURE.get(view)) is not None:
        cap.set(cv2.CAP_PROP_EXPOSURE, st.get("exposure", EXPOSURE.get(view)))
    if st.get("gain") is not None:
        cap.set(cv2.CAP_PROP_GAIN, st["gain"])
    cap.set(cv2.CAP_PROP_AUTO_WB, 0)
    t = settings.get(view, {}).get("wb_temperature")
    if t:
        cap.set(cv2.CAP_PROP_WB_TEMPERATURE, t)


def correct(img_bgr, view, settings: dict):
    """Software gains (BGR) on top of the hardware white balance; identity if none saved."""
    g = settings.get(view, {}).get("gains_bgr")
    if not g:
        return img_bgr
    return np.clip(img_bgr.astype(np.float32) * np.asarray(g, np.float32), 0, 255).astype(np.uint8)


def light_square_colour(img_bgr, view, cfg):
    """Median BGR of the light squares' inner patches (a piece on a square is rejected by the per-square spread)."""
    from real.boardlayout import layout_from_board_model
    from board_geometry import Camera, load_board_model
    L = layout_from_board_model(load_board_model(cfg.board_model), cfg.robot_color, cfg.setup, cfg.arm)
    cam = {c["name"]: Camera.from_dict(c) for c in json.load(open(cfg.extrinsics_overhead))}[view]
    top, S = L.board_top * 1000.0, L.square * 1000.0
    per_sq = []
    for f in range(8):
        for r in range(8):
            if (f + r) % 2 == 0:                   # a1 (0, 0) is a dark square
                continue
            c = L.square_xy("abcdefgh"[f] + str(r + 1)) * 1000.0
            q = np.array([[c[0] + dx * 0.3 * S, c[1] + dy * 0.3 * S, top] for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
            m = np.zeros(img_bgr.shape[:2], np.uint8)
            cv2.fillPoly(m, [np.round(cam.project(q)).astype(np.int32)], 1)
            px = img_bgr[m.astype(bool)].astype(float)
            if len(px) < 20:
                continue
            per_sq.append((np.median(px, 0), np.median(px.std(0))))
    spread = np.array([s for _, s in per_sq])
    keep = spread <= np.median(spread) * 1.8 + 2          # pieces / cables / glare make a square's pixels spread out
    return np.median(np.array([c for c, _ in per_sq])[keep], 0)


def cast(bgr):
    """How far from neutral: |B/G - 1| + |R/G - 1|."""
    b, g, r = bgr
    return abs(b / g - 1) + abs(r / g - 1)


def set_brightness(cap, view, cfg, target=TARGET):
    """Bisect the view's brightness control until the light squares' brightest channel is at `target`."""
    prop, name, lo, hi = BRIGHTNESS[view]
    for _ in range(8):
        mid = (lo + hi) / 2
        cap.set(prop, int(round(mid)))
        v = light_square_colour(grab_one(cap), view, cfg).max()
        print(f"  {name} {int(round(mid))}: light squares {v:.0f}")
        lo, hi = (mid, hi) if v < target else (lo, mid)
        if hi - lo < 2:
            break
    val = int(round((lo + hi) / 2))
    cap.set(prop, val)
    return name, val


def grab_one(cap, n=6):
    for _ in range(12):
        cap.read()
    return np.mean([cap.read()[1].astype(np.float32) for _ in range(n)], 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    cfg = Config.load(a.config)
    settings = load(cfg)
    out = Path("runs") / f"wb_{time.strftime('%Y%m%d_%H%M%S')}"
    out.mkdir(parents=True, exist_ok=True)
    for view, dev in (("overhead", cfg.cam_overhead), ("diagonal", cfg.cam_diagonal)):
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.cam_size[0]); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.cam_size[1])
        cap.read()
        old_t = cap.get(cv2.CAP_PROP_WB_TEMPERATURE)
        apply_controls(cap, view, {})
        before = grab_one(cap)
        cv2.imwrite(str(out / f"{view}_before.jpg"), before.astype(np.uint8))
        c0 = light_square_colour(before, view, cfg)
        print(f"{view}: now {old_t:.0f} K, light squares BGR {np.round(c0)} (cast {cast(c0):.2f})")
        if a.check:
            if view in settings:
                c1 = light_square_colour(correct(before, view, settings), view, cfg)
                print(f"  with the saved correction: BGR {np.round(c1)} (cast {cast(c1):.2f})")
            cap.release()
            continue
        cap.set(cv2.CAP_PROP_WB_TEMPERATURE, 4300)
        bname, bval = set_brightness(cap, view, cfg)
        sweep = []
        for t in TEMPS:
            cap.set(cv2.CAP_PROP_WB_TEMPERATURE, t)
            img = grab_one(cap)
            got = cap.get(cv2.CAP_PROP_WB_TEMPERATURE)
            c = light_square_colour(img, view, cfg)
            sweep.append((cast(c), t, c, img))
            print(f"  {t} K (camera reports {got:.0f}): BGR {np.round(c)}, cast {cast(c):.2f}")
        best = min(sweep, key=lambda s: s[0])
        _, t, c, img = best
        gains = (c.mean() / c).tolist()                     # neutral at the same mean brightness
        if max(c) > 245:                                   # still clipped at this temperature: pull brightness down
            print(f"  {t} K clips ({np.round(c)}): brightness again")
            cap.set(cv2.CAP_PROP_WB_TEMPERATURE, t)
            bname, bval = set_brightness(cap, view, cfg)
            img = grab_one(cap)
            c = light_square_colour(img, view, cfg)
            gains = (c.mean() / c).tolist()
        settings[view] = dict(wb_temperature=int(t), gains_bgr=[round(x, 4) for x in gains],
                              exposure=int(cap.get(cv2.CAP_PROP_EXPOSURE)), gain=int(cap.get(cv2.CAP_PROP_GAIN)),
                              light_squares_bgr_raw=[round(float(x), 1) for x in c],
                              measured=time.strftime("%Y-%m-%d %H:%M"))
        cap.set(cv2.CAP_PROP_WB_TEMPERATURE, t)
        cap.release()
        after = correct(img.astype(np.uint8), view, settings)
        cv2.imwrite(str(out / f"{view}_after.jpg"), after)
        c1 = light_square_colour(after, view, cfg)
        print(f"  -> {t} K + gains BGR {np.round(gains, 3)}: light squares BGR {np.round(c1)} (cast {cast(c1):.3f})")
    if not a.check:
        settings_path(cfg).write_text(json.dumps(settings, indent=1))
        print("saved", settings_path(cfg), "| before/after frames in", out,
              "| retake the empty-board reference: find_pieces.py --save_empty")


if __name__ == "__main__":
    main()
