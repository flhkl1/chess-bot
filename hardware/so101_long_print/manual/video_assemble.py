"""Assemble the explainer video from rendered shot frames, cards and still pages.  python video_assemble.py <workdir> <out.mp4>"""
import json, sys, pathlib, subprocess, shutil
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import compose as C
from PIL import Image, ImageDraw
work = pathlib.Path(sys.argv[1]); out = pathlib.Path(sys.argv[2]); seg = work/"seg"; seg.mkdir(exist_ok=True); cards = work/"cards"; cards.mkdir(exist_ok=True)
PAGES = pathlib.Path(__file__).parent/"pages"; F = C.font; W, H = 1920, 1080; shots = {s["name"]: s for s in json.load(open(work/"shots.json"))}
def card(name, draw):
    im = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(im); draw(d); p = cards/f"{name}.png"; im.save(p); return p
def title(d):
    d.rectangle((0, 0, W, 150), fill=C.RED); d.text((W//2, 75), "PROTOTYPE: not final, checks still open", font=F(60), fill="white", anchor="mm")
    d.text((W//2, 400), "Long SO-101 follower", font=F(150), fill=C.DARK, anchor="mm"); d.text((W//2, 560), "Build video", font=F(100), fill=C.ORANGE, anchor="mm")
    d.rounded_rectangle((150, 720, W-150, 860), 30, fill=(235, 245, 255), outline=C.BLUE, width=6); d.text((W//2, 790), "Converting a built arm? Do bag T and skip bag 1.", font=F(56), fill=C.BLUE, anchor="mm")
def bagcard(n, t):
    def f(d):
        d.rounded_rectangle((W//2-170, 250, W//2+170, 560), 50, fill=C.ORANGE); d.text((W//2, 405), n, font=F(240), fill="white", anchor="mm"); d.text((W//2, 700), t, font=F(90), fill=C.DARK, anchor="mm")
    return f
def endcard(d):
    d.text((W//2, 300), "Next: bring-up", font=F(150), fill=C.DARK, anchor="mm"); d.text((W//2, 480), "Calibration comes after the build. Recalibrate after a conversion.", font=F(52), fill=C.DARK, anchor="mm")
    d.rounded_rectangle((200, 640, W-200, 900), 30, fill=(253, 238, 238), outline=C.RED, width=6)
    for i, t in enumerate(("Prototype: not final.", "Open: T5 pin-boss creep check, T11 clamp pull test.", "Spring measured; the sim re-check is pending.")): d.text((W//2, 700+i*70), t, font=F(46), fill=C.RED, anchor="mm")
def page_still(name, pg):
    im = Image.new("RGB", (W, H), "white"); p = Image.open(PAGES/pg).convert("RGB"); p = p.crop((0, 0, p.width, 1480)); s = 950/p.height; p = p.resize((int(p.width*s), 950), Image.LANCZOS); im.paste(p, ((W-p.width)//2, 10)); q = cards/f"{name}.png"; im.save(q); return q
def run(cmd): r = subprocess.run(cmd, capture_output=True, text=True); assert r.returncode == 0, r.stderr[-800:]
def still_seg(name, png, secs, cap=None):
    vf = "format=yuv420p"
    if cap:
        (work/f"{name}.txt").write_text(cap); vf = f"drawtext=fontfile={C.FB}:textfile={work/(name+'.txt')}:fontsize=46:fontcolor=0x1e1e24:box=1:boxcolor=white@0.88:boxborderw=18:x=(w-text_w)/2:y=h-120,format=yuv420p"
    run(["ffmpeg", "-y", "-loop", "1", "-framerate", "25", "-i", str(png), "-t", str(secs), "-vf", vf, "-r", "25", "-c:v", "libx264", "-crf", "18", "-preset", "medium", str(seg/f"{name}.mp4")]); return seg/f"{name}.mp4"
def shot_seg(name):
    if (seg/f"{name}.mp4").exists(): return seg/f"{name}.mp4"
    s = shots[name]; (work/f"{name}.txt").write_text(s["caption"])
    vf = f"drawtext=fontfile={C.FB}:textfile={work/(name+'.txt')}:fontsize=46:fontcolor=0x1e1e24:box=1:boxcolor=white@0.88:boxborderw=18:x=(w-text_w)/2:y=h-120,format=yuv420p"
    run(["ffmpeg", "-y", "-framerate", "10", "-i", str(work/"frames"/name/"f%04d.png"), "-vf", vf, "-r", "25", "-c:v", "libx264", "-crf", "18", "-preset", "medium", str(seg/f"{name}.mp4")]); return seg/f"{name}.mp4"
order = [still_seg("title", card("title", title), 4.5)]
for n, t, sh in (("T", "Teardown (only if converting)", ["T"]), ("1", "Base and motor 1", ["b1"]), ("2", "New shoulder bracket", ["b2"]), ("3", "Long upper arm", ["b3"]), ("4", "Long forearm", ["b4"]), ("5", "Wrist and gripper", ["b5"]), ("6", "Steel pins and spring", ["s6a", "s6b", "s6c"]), ("7", "Cables", None), ("8", "Base hold-down", ["b8"])):
    order.append(still_seg(f"card{n}", card(f"card{n}", bagcard(n, t)), 1.6))
    if sh: order += [shot_seg(x) for x in sh]
    else:
        order.append(still_seg("cab1", page_still("cab1", "m7_2.png"), 5.5, "Bag 7: long cables on the two long hops")); order.append(still_seg("cab2", page_still("cab2", "m7_1.png"), 5.0, "Same direction at both ends: pin 1 to pin 1"))
order.append(still_seg("end", card("end", endcard), 6.0))
(work/"list.txt").write_text("".join(f"file '{p}'\n" for p in order))
run(["ffmpeg", "-y", "-f", "concat", "-safe", "0", "-i", str(work/"list.txt"), "-c", "copy", "-movflags", "+faststart", str(out)]); print("OK", out)
