"""Re-burn shorter captions on already-encoded shot segments (the PNG frames are deleted after encoding).  python rail_video_recaption.py <workdir>"""
import sys, pathlib, subprocess, shutil
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import compose as C
work = pathlib.Path(sys.argv[1]); seg = work/"seg"
CAP = {"marks": "Bag 1: chalk the centre line, mark 12 spots, drill, screw in the M8 inserts", "beam": "Bag 2: 4080 beam in two halves, 12 brackets, bolted to the inserts, shimmed",
       "rails": "Bags 3 and 4: two rails parallel to 0.05 mm, four blocks, the carriage plate", "power": "Bag 7: power on, home to the switch, slide out and back, measure"}
for n, cap in CAP.items():
    (work/f"{n}_c2.txt").write_text(cap); src = seg/f"{n}.mp4"; tmp = seg/f"{n}_new.mp4"
    vf = f"drawbox=x=0:y=930:w=1920:h=150:color=white:t=fill,drawtext=fontfile={C.FB}:textfile={work/(n+'_c2.txt')}:fontsize=44:fontcolor=0x1e1e24:x=(w-text_w)/2:y=h-120,format=yuv420p"
    r = subprocess.run(["ffmpeg", "-y", "-i", str(src), "-vf", vf, "-r", "25", "-c:v", "libx264", "-crf", "18", "-preset", "medium", str(tmp)], capture_output=True, text=True); assert r.returncode == 0, r.stderr[-500:]
    shutil.move(tmp, src); print("recaptioned", n)
