"""Replay the overhead reader (PiecePose) on SAVED overhead frames of KNOWN positions, with and without the per-frame tone
correction (ik_chess/real/tone.py, #603), and print accuracy numbers ONLY. Run it ON the robot PC: the frames show the room and
never leave it. It writes no image, shows none, and prints no file name (counts and levels only).

The cases: a JSON-lines file, one frame per line, {"frame": "path/to/overhead.jpg", "fen": "<the position on the board>"}
(the frame as the runner saved it, runs/<run>/reads/read_NNN.jpg or the overhead frame of a board check), or one folder of
frames that all show one position:  --dir FOLDER --fen "<FEN>".  The position is the truth AND the tone correction's
reference (its empty squares): the same information the game has when it reads the board.

    scripts/long_arm/ik_py.sh scripts/long_arm/replay_reader_tone.py --config calib/ik_real_long.json --cases cases.jsonl
    scripts/long_arm/ik_py.sh scripts/long_arm/replay_reader_tone.py --config calib/ik_real_long.json --dir runs/<run>/reads --fen "<FEN>"

Daytime levels first: add --levels (no model) on DAYTIME frames to get the light and dark targets for setup "tone_correct".
Per mode (tone correction off, on) it prints per-square counts: right empty / right piece (type and colour) / missed (a piece read
as empty) / false (an empty square read as a piece) / wrong colour / wrong type, the confusion counts "truth -> read" (. = empty),
and, for the correction, how many frames it was applied to and the level of the light squares before (its fit) and after (the target).
Reading the arm's position is not needed: run it with the arm idle (the model uses the CPU or the GPU: `chessbot` decides).
"""
import argparse
import copy
import json
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, "ik_chess")
from real import paths  # noqa: E402,F401

import chess  # noqa: E402
import cv2  # noqa: E402
import numpy as np  # noqa: E402

from real import piecepose as PP  # noqa: E402
from real import tone as T  # noqa: E402
from real.config import Config  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--config", default="calib/ik_real_long.json")
ap.add_argument("--cases", help="JSON lines {frame, fen}")
ap.add_argument("--dir", help="a folder of frames that all show --fen")
ap.add_argument("--fen")
ap.add_argument("--levels", action="store_true", help="no model: print the median level of the empty light and dark squares on these frames (run it on DAYTIME frames: main sets setup tone_correct light/dark from it)")
ap.add_argument("--dark", type=float, default=None, help=f"dark squares' target level (default {T.DARK}, a placeholder)")
ap.add_argument("--light", type=float, default=None, help=f"light squares' target level (default {T.LIGHT})")
a = ap.parse_args()

cases = []
if a.cases:
    cases += [json.loads(line) for line in Path(a.cases).read_text().splitlines() if line.strip()]
if a.dir:
    if not a.fen:
        sys.exit("--dir needs --fen")
    cases += [{"frame": str(p), "fen": a.fen} for p in sorted(Path(a.dir).iterdir()) if p.suffix.lower() in (".jpg", ".jpeg", ".png")]
if not cases:
    sys.exit("no frames: give --cases or --dir with --fen")

cfg = Config.load(a.config)
if a.levels:
    tc, L, D, n = T.ToneCorrector.from_config(cfg), [], [], 0
    for case in cases:
        img = cv2.imread(case["frame"])
        if img is None:
            continue
        n += 1
        lv = tc.levels(img, [chess.square_name(q) for q in chess.SQUARES if chess.Board(case["fen"]).piece_at(q) is None])
        ok = {q: v for q, v in lv.items() if v[0] < T.CLIP}
        L.append(np.median([v[0] for q, v in ok.items() if T.is_light(q)] or [np.nan]))
        D.append(np.median([v[0] for q, v in ok.items() if not T.is_light(q)] or [np.nan]))
    print(f"{n} frames: empty light squares' level (brightest channel, of 255) median {np.nanmedian(L):.1f} (per-frame range {np.nanmin(L):.0f}-{np.nanmax(L):.0f}); "
          f"empty dark squares' level median {np.nanmedian(D):.1f} (range {np.nanmin(D):.0f}-{np.nanmax(D):.0f})")
    print(f'-> setup "tone_correct": {{"light": {np.nanmedian(L):.0f}, "dark": {np.nanmedian(D):.0f}}}')
    sys.exit(0)
pp = PP._model(dict(getattr(cfg, "recogniser", None) or {}))             # one model for both readers
cfg.recogniser = {**(cfg.recogniser or {}), "warmup": False}


def reader(tone):
    c = copy.deepcopy(cfg)
    c.setup = {k: v for k, v in c.setup.items() if k != "tone_correct"}
    if tone:
        st = {k: v for k, v in (("dark", a.dark), ("light", a.light)) if v is not None}
        c.setup["tone_correct"] = st or True
    return PP.PiecePoseReader(c, grab=None, pp=pp)


readers = {"tone off": reader(False), "tone on": reader(True)}
res = {m: dict(n=Counter(), conf=Counter(), per_frame=[]) for m in readers}
tone_info = dict(frames=0, applied=0, gamma=[], light_before=[], light_after=[])
used = 0
for case in cases:
    img = cv2.imread(case["frame"])
    if img is None:
        continue
    board = chess.Board(case["fen"])
    used += 1
    for mode, rd in readers.items():
        rd.expect(board)
        seen = rd.read(img)
        wrong = 0
        for q in chess.SQUARES:
            sq, p = chess.square_name(q), board.piece_at(q)
            got = seen.get(sq)
            tl = p.symbol() if p else "."
            rl = (got["letter"] if got is not None else ".")
            if p is None:
                kind = "right empty" if got is None else "false"
            elif got is None:
                kind = "missed"
            elif rd.white(got) != bool(p.color):
                kind = "wrong colour"
            elif got["letter"].upper() != p.symbol().upper():
                kind = "wrong type"
            else:
                kind = "right piece"
            res[mode]["n"][kind] += 1
            if kind not in ("right empty", "right piece"):
                wrong += 1
                res[mode]["conf"][f"{tl} -> {rl if got is None else ('w' if rd.white(got) else 'b') + '/' + rl.upper()}"] += 1
        res[mode]["per_frame"].append(wrong)
    tc = readers["tone on"].tone
    tone_info["frames"] += 1
    if tc.last.get("applied"):
        tone_info["applied"] += 1
        tone_info["gamma"].append(tc.last["gamma"])
        tone_info["light_before"].append(tc.last["light_median"])
        out = tc(img, readers["tone on"].empty)                             # the level the model sees: measure it on the corrected frame
        lv = tc.levels(out, [s for s in readers["tone on"].empty if T.is_light(s)])
        tone_info["light_after"].append(float(np.median([v[0] for v in lv.values()])) if lv else float("nan"))

print(f"frames {used} of {len(cases)} cases, {used * 64} squares per mode")
for mode, r in res.items():
    n = r["n"]
    tot = sum(n.values())
    ok = n["right empty"] + n["right piece"]
    print(f"\n{mode}: {ok}/{tot} squares right ({100 * ok / max(tot, 1):.2f} %)")
    print("  " + ", ".join(f"{k} {n[k]}" for k in ("right empty", "right piece", "missed", "false", "wrong colour", "wrong type")))
    print("  confusion (truth -> read, w/b = colour read): " + (", ".join(f"{k}: {v}" for k, v in sorted(r["conf"].items(), key=lambda kv: -kv[1])) or "none"))
    pf = np.array(r["per_frame"])
    print(f"  wrong squares per frame: median {np.median(pf):.0f}, max {pf.max() if len(pf) else 0}, frames with none wrong {int((pf == 0).sum())}")
t = tone_info
print(f"\ntone correction applied to {t['applied']} of {t['frames']} frames"
      + (f"; fitted gamma median {np.median(t['gamma']):.2f}; light squares' level before (fit) median {np.median(t['light_before']):.0f}, "
         f"after {np.nanmedian(t['light_after']):.0f} (target {readers['tone on'].tone.s.light:.0f})" if t["applied"] else ""))
a_ok = sum(res["tone on"]["n"][k] for k in ("right empty", "right piece"))
b_ok = sum(res["tone off"]["n"][k] for k in ("right empty", "right piece"))
print(f"squares right: tone off {b_ok}, tone on {a_ok}  ->  {'ON WINS' if a_ok > b_ok else 'NO WIN'} ({a_ok - b_ok:+d})")
