"""Assemble the explainer video from rendered shot frames, cards and still pages.  python video_assemble.py <workdir> <out.mp4>"""
import json, sys, pathlib, subprocess, shutil
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import compose as C
from PIL import Image, ImageDraw
work = pathlib.Path(sys.argv[1]); out = pathlib.Path(sys.argv[2]); seg = work/"seg"; seg.mkdir(exist_ok=True); cards = work/"cards"; cards.mkdir(exist_ok=True)
F = C.font; W, H = 1920, 1080; shots = {s["name"]: s for s in json.load(open(work/"shots.json"))}
def card(name, draw):
    im = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(im); draw(d); p = cards/f"{name}.png"; im.save(p); return p
def title(d):
    d.rectangle((0, 0, W, 150), fill=C.RED); d.text((W//2, 75), "DRAFT: not final, not verified on hardware", font=F(60), fill="white", anchor="mm")
    d.text((W//2, 380), "Simul rail", font=F(150), fill=C.DARK, anchor="mm"); d.text((W//2, 540), "Option A: V-wheels on two beams, on top of a 2x4 deck", font=F(70), fill=C.ORANGE, anchor="mm")
    d.rounded_rectangle((150, 700, W-150, 900), 30, fill=(235, 245, 255), outline=C.BLUE, width=6)
    d.text((W//2, 770), "2040 V-slot beams, 18 wheels on a plate, STS3215 servo and belt.", font=F(52), fill=C.BLUE, anchor="mm"); d.text((W//2, 840), "Bench-test the wheels first: page 0.7 of the manual.", font=F(52), fill=C.BLUE, anchor="mm")
def bagcard(n, t):
    def f(d):
        d.rounded_rectangle((W//2-170, 250, W//2+170, 560), 50, fill=C.ORANGE); d.text((W//2, 405), n, font=F(240), fill="white", anchor="mm"); d.text((W//2, 700), t, font=F(90), fill=C.DARK, anchor="mm")
    return f
def endcard(d):
    d.text((W//2, 300), "Draft: what is still open", font=F(130), fill=C.DARK, anchor="mm")
    d.rounded_rectangle((200, 460, W-200, 920), 30, fill=(253, 238, 238), outline=C.RED, width=6)
    for i, t in enumerate(("Wheel stiffness (#229): bench test, 4 wheels first.", "Chain lane: the +y boards need to be 112 mm from the beam line.", "Station positions (#345, #315); arm base hold-down (#61).", "Printed servo mount and hub: measure the servo and horn.", "12 V headroom for a 7th servo; reach check with this plate.")): d.text((W//2, 530+i*80), t, font=F(42), fill=C.RED, anchor="mm")
def page_still(name, pg):
    im = Image.new("RGB", (W, H), "white"); p = Image.open(PAGES/pg).convert("RGB"); p = p.crop((0, 0, p.width, 1480)); s = 950/p.height; p = p.resize((int(p.width*s), 950), Image.LANCZOS); im.paste(p, ((W-p.width)//2, 10)); q = cards/f"{name}.png"; im.save(q); return q
def run(cmd): r = subprocess.run(cmd, capture_output=True, text=True); assert r.returncode == 0, r.stderr[-800:]
def still_seg(name, png, secs, cap=None):
    vf = "format=yuv420p"
    if cap:
        (work/f"{name}.txt").write_text(cap); vf = f"drawtext=fontfile={C.FB}:textfile={work/(name+'.txt')}:fontsize=40:fontcolor=0x1e1e24:box=1:boxcolor=white@0.88:boxborderw=18:x=(w-text_w)/2:y=h-120,format=yuv420p"
    run(["ffmpeg", "-y", "-loop", "1", "-framerate", "25", "-i", str(png), "-t", str(secs), "-vf", vf, "-r", "25", "-c:v", "libx264", "-crf", "18", "-preset", "medium", str(seg/f"{name}.mp4")]); return seg/f"{name}.mp4"
def shot_seg(name):
    if (seg/f"{name}.mp4").exists(): return seg/f"{name}.mp4"
    s = shots[name]; (work/f"{name}.txt").write_text(s["caption"])
    vf = f"drawtext=fontfile={C.FB}:textfile={work/(name+'.txt')}:fontsize=40:fontcolor=0x1e1e24:box=1:boxcolor=white@0.88:boxborderw=18:x=(w-text_w)/2:y=h-120,format=yuv420p"
    run(["ffmpeg", "-y", "-framerate", "10", "-i", str(work/"frames"/name/"f%04d.png"), "-vf", vf, "-r", "25", "-c:v", "libx264", "-crf", "18", "-preset", "medium", str(seg/f"{name}.mp4")]); return seg/f"{name}.mp4"
order = [still_seg("title", card("title", title), 4.5)]
for n, t_, sh in (("1", "The 2x4 deck", ["deck", "marks"]), ("2", "The two beams", ["beam"]), ("3", "Plate, wheels, preload", ["wheels"]), ("5", "Belt drive", ["drive"]), ("6", "Hard stops and cables", ["stops"]), ("7", "Homing and test", ["power"])):
    order.append(still_seg(f"card{n}", card(f"card{n}", bagcard(n, t_)), 1.6)); order += [shot_seg(x) for x in sh]
order.append(still_seg("end", card("end", endcard), 6.0))
(work/"list.txt").write_text("".join(f"file '{p}'\n" for p in order))
run(["ffmpeg", "-y", "-f", "concat", "-safe", "0", "-i", str(work/"list.txt"), "-c", "copy", "-movflags", "+faststart", str(out)]); print("OK", out)
