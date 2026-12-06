"""Encode every shot whose frames are all rendered into seg/<name>.mp4 (silent, H.264 CRF 18, 25 fps from 10 fps frames, burned caption), then delete its PNG frames.  python video_encode_shots.py <workdir>"""
import json, sys, pathlib, shutil, subprocess
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import compose as C
work = pathlib.Path(sys.argv[1]); seg = work/"seg"; seg.mkdir(exist_ok=True)
for s in json.load(open(work/"shots.json")):
    d = work/"frames"/s["name"]; out = seg/f"{s['name']}.mp4"
    if out.exists() or not d.exists() or len(list(d.glob("f*.png"))) < s["n"]: print("skip", s["name"], len(list(d.glob("f*.png"))) if d.exists() else 0, "/", s["n"]); continue
    (work/f"{s['name']}.txt").write_text(s["caption"])
    vf = f"drawtext=fontfile={C.FB}:textfile={work/(s['name']+'.txt')}:fontsize=40:fontcolor=0x1e1e24:box=1:boxcolor=white@0.88:boxborderw=18:x=(w-text_w)/2:y=h-120,format=yuv420p"
    r = subprocess.run(["ffmpeg", "-y", "-framerate", "10", "-i", str(d/"f%04d.png"), "-vf", vf, "-r", "25", "-c:v", "libx264", "-crf", "18", "-preset", "medium", str(out)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr[-600:]
    shutil.rmtree(d); print("encoded + frames deleted:", s["name"])
