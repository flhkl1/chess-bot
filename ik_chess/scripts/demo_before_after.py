"""Silent before-then-after demo video (1080p, EGL, 8x MSAA via render_trace hq, CRF 18, 25 fps) from two REAL executed traces of the same scenario
(record_departure_trace.py or play_game.py traces): title card, BEFORE clip, AFTER clip; each clip carries a banner (what the code was: change, PR, commit/branch) and a
caption (Simulation (MuJoCo) + one-line failure/fix + the executed result read from <trace>.json, so a failing "after" says so on screen).
    MUJOCO_GL=egl python demo_before_after.py OUT.mp4 BEFORE.npz AFTER.npz --title "..." --sub "..." --lb "BEFORE|main without #215|commit 63b39a38" --la "AFTER|PR #215|commit 56a8b969" --explain "failure -> fix"
Audio: none (no music, no effects)."""
import argparse, json, os, shutil, subprocess, tempfile
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("out"); ap.add_argument("before"); ap.add_argument("after")
ap.add_argument("--title", required=True); ap.add_argument("--sub", default="")
ap.add_argument("--lb", required=True, help="'HEADLINE|line2|line3' for the BEFORE half"); ap.add_argument("--la", required=True)
ap.add_argument("--explain", required=True, help="one line: the failure and the fix"); ap.add_argument("--workers", type=int, default=2)
ap.add_argument("--hold", type=float, default=1.5, help="seconds each clip's last frame is held")
a = ap.parse_args()
from ik_chess.record import render_trace

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
tmp = tempfile.mkdtemp(dir=os.path.expanduser("~/.cache/claude-scratch/demovideo"))


def esc(s):
    return s.replace("\\", "\\\\").replace(":", "\\:").replace("'", "’").replace("%", "\\%")


def txt(s, x, y, size, color="white", box=True):
    return f"drawtext=fontfile={FONT}:text='{esc(s)}':x={x}:y={y}:fontsize={size}:fontcolor={color}" + (":box=1:boxcolor=black@0.62:boxborderw=10" if box else "")


def result_line(npz):
    r = json.loads(Path(npz + ".json").read_text())
    if r["ok"]:
        return f"Executed result: move {r['san']} COMPLETED ({r['frames']} trace frames)", "0x7CFC9A"
    import re
    why = " ".join(re.sub(r"\(.*?\)", "", r["why"]).split())
    return f"Executed result: move {r['san']} FAILED at '{r['phase']}': {why.replace(" at the current pose", "")[:88]}", "0xFF6B6B"


try:
    clips = []
    for tag, npz, lab in (("before", a.before, a.lb), ("after", a.after, a.la)):
        raw = os.path.join(tmp, f"{tag}_raw.mp4")
        render_trace(npz, raw, cam="threeq", inset="overhead", workers=a.workers, crf=12, fps=25, interp=2, caption="", audio=False)
        head, l2, l3 = (lab.split("|") + ["", ""])[:3]
        rl, rc = result_line(npz)
        col = "0xFFD166" if tag == "before" else "0x7CFC9A"
        import textwrap
        ex = textwrap.wrap(a.explain, 105)[:2]
        ys = [940, 978] if len(ex) == 2 else [978]
        vf = ",".join([f"tpad=stop_mode=clone:stop_duration={a.hold}", txt(head, 30, 24, 44, col), txt(l2, 30, 84, 32), txt(l3, 30, 128, 28, "0xCCCCCC"),
                       txt("Simulation (MuJoCo)", 30, 896, 32)] + [txt(e, 30, y, 26) for e, y in zip(ex, ys)] + [txt(rl, 30, 1024, 26, rc)])
        out = os.path.join(tmp, f"{tag}.mp4")
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", raw, "-vf", vf, "-an", "-c:v", "libx264", "-crf", "12", "-preset", "veryfast", "-pix_fmt", "yuv420p", "-r", "25", out], check=True)
        clips.append(out)
    card = ",".join([txt(a.title, "(w-text_w)/2", 400, 60 if len(a.title) <= 45 else 44, box=False), txt(a.sub, "(w-text_w)/2", 500, 34, "0xCCCCCC", box=False), txt("Simulation (MuJoCo)  |  same scenario, before then after  |  silent", "(w-text_w)/2", 600, 30, "0xCCCCCC", box=False)])
    cardmp4 = os.path.join(tmp, "card.mp4")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "lavfi", "-i", "color=c=0x101418:s=1920x1080:r=25:d=3", "-vf", card, "-an", "-c:v", "libx264", "-crf", "12", "-pix_fmt", "yuv420p", cardmp4], check=True)
    lst = os.path.join(tmp, "l.txt")
    Path(lst).write_text("".join(f"file '{p}'\n" for p in [cardmp4] + clips))
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", lst, "-an", "-c:v", "libx264", "-crf", "18", "-preset", "slow", "-pix_fmt", "yuv420p", "-r", "25", "-movflags", "+faststart", a.out], check=True)
    print("wrote", a.out)
finally:
    shutil.rmtree(tmp, ignore_errors=True)
r = subprocess.run(["ffmpeg", "-v", "error", "-i", a.out, "-f", "null", "-"], capture_output=True, text=True)       # integrity: the whole file must decode without a single error
assert not r.stderr.strip(), "output does not decode cleanly: " + r.stderr[:300]
print("decode check OK")
