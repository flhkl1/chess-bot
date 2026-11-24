"""Real-robot highlights reel from run folders (overhead camera only: the side and wrist cameras show people).
usage: python scripts/real_highlights.py SPEC.json OUT.mp4
SPEC = {"segments": [{"src": path, "t0": s, "t1": s, "speed": 2, "lines": ["caption 1", "caption 2"], "events": path-to-events.jsonl-or-null, "t_run0": video seconds of run time 0}, ...],
        "title": ["line", ...], "end": ["line", ...]}
Look: 1080p 25 fps CRF 18, small outlined captions (2 % of the height) top left, a blur over the printed book/label region of the overhead view.
Audio (OFF by default; the recordings have none; spec "audio": true turns it on): faint public-domain guitar bed (ik_chess.audio) + synthetic clack at human moves + 'no' cue at robot aborts, mastered to -1.5 dBTP."""
import json, os, shutil, subprocess, sys, tempfile

import numpy as np
from scipy.io import wavfile

from ik_chess.audio import mix, music, sfx

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FPS = 25
BLUR = [(880, 0, 400, 125), (1110, 235, 170, 70)]            # x, y, w, h in the 1280x720 overhead frame: book titles and a printed label


def esc(s):
    return s.replace("\\", "\\\\").replace(":", "\\:").replace("'", "’").replace("%", "\\%")


def drawtext(lines, size=22, y0=12, x0=16):
    out = []
    for i, l in enumerate(lines):
        out.append(f"drawtext=fontfile={FONT}:text='{esc(l)}':x={x0}:y={y0 + int(i * size * 1.4)}:fontsize={size}:fontcolor=white@0.96:borderw=2:bordercolor=black@0.85:shadowx=2:shadowy=2:shadowcolor=black@0.5")
    return ",".join(out)


def seg_filter(s):
    blur = BLUR if s.get('blur', True) else []
    v = f"[0:v]trim=start={s['t0']}:end={s['t1']},setpts=(PTS-STARTPTS)/{s['speed']},fps={FPS},"
    split = "split=" + str(1 + len(blur))
    names = "".join(f"[b{i}]" for i in range(len(blur)))
    v += f"{split}[m]{names};" if blur else ""
    chain = "[m]" if blur else ""
    for i, (x, y, w, h) in enumerate(blur):
        v += f"[b{i}]crop={w}:{h}:{x}:{y},boxblur=20:2:8:2[bl{i}];{chain}[bl{i}]overlay={x}:{y}[o{i}];"
        chain = f"[o{i}]"
    v += f"{chain}scale=1920:1080:flags=lanczos,{drawtext(s['lines'])},format=yuv420p[v]"
    return v


def label(txt, x, y, size=18):
    return (f"drawtext=fontfile={FONT}:text='{esc(txt)}':x={x}:y={y}:fontsize={size}:fontcolor=white@0.9:borderw=2:bordercolor=black@0.85")


def multi_cmd(s, p):
    """Overhead (1312x738) + side camera rotated to portrait (608x1080, right column) + wrist camera (608x342, bottom left); captions over the overhead pane."""
    d = (s["t1"] - s["t0"]) / s["speed"]
    tr = f"trim=start={s['t0']}:end={s['t1']},setpts=(PTS-STARTPTS)/{s['speed']},fps={FPS}"
    fc = (f"[0:v]{tr},scale=1312:738:flags=lanczos[ov];[1:v]{tr},transpose=1,scale=608:1080:flags=lanczos[sd];[2:v]{tr},hflip,vflip,scale=608:342:flags=lanczos[wr];"
          f"[3:v][ov]overlay=0:0[a];[a][sd]overlay=1312:0[b];[b][wr]overlay=0:738,{drawtext(s['lines'], y0=760, x0=640)},{label('side camera', 1330, 1050)},{label('wrist camera', 16, 1050)},"
          f"{label('overhead camera', 1150, 706)},format=yuv420p[v]")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", s["src"], "-i", s["side"], "-i", s["wrist"], "-f", "lavfi", "-i", f"color=c=black:s=1920x1080:r={FPS}:d={d:.3f}",
                    "-filter_complex", fc, "-map", "[v]", "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-an", p], check=True)


def card(lines, secs, out):
    vf = drawtext(lines, size=34, y0=470)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "lavfi", "-i", f"color=c=0x101010:s=1920x1080:r={FPS}:d={secs}", "-vf", vf + ",format=yuv420p",
                    "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", out], check=True)


spec = json.load(open(sys.argv[1]))
out = sys.argv[2]
tmp = tempfile.mkdtemp(dir=os.path.expanduser("~/.cache/claude-scratch/video"))
try:
    parts, cues, t_out = [], [], 0.0
    if spec.get("title"):
        p = os.path.join(tmp, "title.mp4"); card(spec["title"], 3, p); parts.append(p); t_out += 3
    for k, s in enumerate(spec["segments"]):
        p = os.path.join(tmp, f"s{k}.mp4")
        if s.get("side"):
            multi_cmd(s, p)
        else:
            subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", s["src"], "-filter_complex", seg_filter(s), "-map", "[v]", "-c:v", "libx264", "-crf", "18",
                            "-preset", "veryfast", "-an", p], check=True)
        parts.append(p)
        if s.get("events"):                                         # video time of an event = t_run0 + event time; output time through the speed-up
            for line in open(s["events"]):
                e = json.loads(line)
                kind = {"human_move": "clack", "abort": "no"}.get(e.get("event"))
                tv = s.get("t_run0", 0.0) + e["t"]
                if kind and s["t0"] <= tv < s["t1"] and (kind != "no" or "move" not in e):
                    cues.append((t_out + (tv - s["t0"]) / s["speed"], kind))
        t_out += (s["t1"] - s["t0"]) / s["speed"]
    if spec.get("end"):
        p = os.path.join(tmp, "end.mp4"); card(spec["end"], 3, p); parts.append(p); t_out += 3
    lst = os.path.join(tmp, "l.txt"); open(lst, "w").write("".join(f"file '{p}'\n" for p in parts))
    silent = os.path.join(tmp, "silent.mp4")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", lst, "-c", "copy", silent], check=True)
    T = t_out
    if not spec.get("audio", False):                                # SILENT by default (user rule: demo videos have no music and no sound effects); spec "audio": true adds the bed and cues below
        shutil.copy(silent, out)
        print("wrote", out, round(T, 1), "s (silent)")
        raise SystemExit(0)
    n = int(T * sfx.SR)
    fx = np.zeros((n + sfx.SR, 2))
    if not spec.get("sfx", True):
        cues = []
    for t, kind in cues:
        y = {"clack": lambda r: sfx.clack(1, r), "no": lambda r: sfx.no_cue(r)}[kind](np.random.default_rng(int(t * 1000)))
        i = int(t * sfx.SR); fx[i:i + len(y), 0] += y * 0.7; fx[i:i + len(y), 1] += y * 0.7
    if cues:
        fx *= 10 ** (sfx.SFX_PEAK_DB / 20) / max(np.abs(fx).max(), 1e-9)
    if spec.get("music_files"):                                     # real recordings, music only: set the bed level (LUFS), no master-to-peak stage
        m = music.bed_from_files(spec["music_files"], T, lufs=spec.get("music_lufs", -22.0))[:n].astype(np.float32)
    else:
        m = (fx[:n] + music.bed(T)[:n]).astype(np.float32)
        m *= np.float32(10 ** ((mix.MASTER_DBTP - mix.true_peak_dbtp(m)) / 20))
    wav = os.path.join(tmp, "a.wav"); wavfile.write(wav, sfx.SR, m)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", silent, "-i", wav, "-map", "0:v", "-map", "1:a", "-c:v", "copy", "-c:a", "aac", "-b:a", "192k", "-shortest", out], check=True)
    print("wrote", out, round(T, 1), "s", len(cues), "sfx cues")
finally:
    shutil.rmtree(tmp, ignore_errors=True)
