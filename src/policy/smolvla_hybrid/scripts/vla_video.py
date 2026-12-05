import os, sys, json, subprocess, time
os.environ.update(SO101_ARM="ext", HF_LEROBOT_HOME="/content/vla-data", MUJOCO_GL="egl", PYOPENGL_PLATFORM="egl")
sys.path.insert(0, "/content/vla-chess")
os.chdir("/content/vla-chess")
import numpy as np, mujoco
from PIL import Image, ImageDraw, ImageFont
from chess.real import phases
from chess.sim import eval_hybrid as E, expert as X, scene, truth

CK, EV = sys.argv[1], sys.argv[2]
NOISE = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0
SPEED = 2.0
FPS = 30
OUT = "/content/video"
os.makedirs(OUT, exist_ok=True)

cap = {"ph": []}
_sig = truth.Signals


def grab(trace, meta, piece):
    cap["trace"] = np.asarray(trace)
    return _sig(trace, meta, piece)


E.truth.Signals = grab
_HD = E.H.HybridDriver


class HD(_HD):
    def __init__(s, *a, **k):
        super().__init__(*a, **k)
        cap["drv"] = s


E.H.HybridDriver = HD
_step = mujoco.mj_step


def step(m, d):
    _step(m, d)
    cap["ph"].append(cap["drv"].phase if "drv" in cap else "A")


mujoco.mj_step = step

W, H = 640, 360
vm, vmeta = scene.build(cam_w=W, cam_h=H)
vm.vis.global_.offwidth, vm.vis.global_.offheight = 1280, 720
rb = mujoco.Renderer(vm, height=H, width=W)
rs = mujoco.Renderer(vm, height=H // 2, width=W // 2)
vd = mujoco.MjData(vm)
fc = mujoco.MjvCamera()
fc.type = mujoco.mjtCamera.mjCAMERA_FREE
fc.lookat[:] = [0.0, 0.16, 0.13]
fc.distance, fc.azimuth, fc.elevation = 0.74, 140.0, -26.0


def font(s):
    for f in ("/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
              "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"):
        if os.path.exists(f):
            return ImageFont.truetype(f, s)
    return ImageFont.load_default(size=s)


F1, F2, F3 = font(24), font(20), font(34)
PH = {"A": "A  IK: move above the king (aim error)", "C": "C  IK: carry to the target square", "E": "E  IK: return home"}


def views(q):
    vd.qpos[:] = q
    mujoco.mj_forward(vm, vd)
    rb.update_scene(vd, camera=fc)
    big = rb.render().copy()
    rs.update_scene(vd, camera=scene.WRIST_CAM)
    w = rs.render().copy()
    rs.update_scene(vd, camera=scene.OVERHEAD_CAM)
    o = rs.render().copy()
    return np.concatenate([big, np.concatenate([w, o], axis=1)], axis=0)


if os.environ.get("STILL"):
    Image.fromarray(views(vmeta["qpos_ready"])).save(f"{OUT}/still.png")
    print("STILL_DONE", flush=True)
    sys.exit(0)

skill = E.PolicySkill(CK, "skills_ext_s0", "cuda", 10, noise_scale=0.0)
cw, chh = skill.cam
model, meta = scene.build(cam_w=cw, cam_h=chh)
ren = mujoco.Renderer(model, height=chh, width=cw)
pl = phases.Planner(scene.BOARD_POSE_JSON, pose_ok=X.self_clearance(model, meta))
sub = max(1, int(round((1.0 / X.TICK_HZ) / model.opt.timestep)))
trials = {t["i"]: t for t in json.load(open("schedules/hard_v1.json"))["trials"]}
rows = json.load(open(EV))


def run(tr, use_skill):
    cap["ph"] = []
    res, end, info, tph, hand = E.run_trial(model, meta, pl, tr, "king", NOISE, 0, skill if use_skill else None,
                                            ren if use_skill else None, 25.0)
    tc = cap["trace"]
    ph = cap["ph"][sub - 1::sub][:len(tc)]
    ph += [ph[-1] if ph else "E"] * (len(tc) - len(ph))
    return dict(res=res, end=end, info=info, trace=tc, ph=ph, label=truth.label(res),
                off=res.get("final_off_mm"), aim=hand.get("noise_a_mm"))


def pick(cands, want_ok, tries=4):
    for r in cands[:tries]:
        tr = trials[r["i"]]
        t0 = time.time()
        v = run(tr, True)
        ok = v["label"] in ("success", "lenient")
        print("vla trial", r["i"], tr["source"], "->", tr["target"], "eval:", r["label"], "rerun:", v["label"],
              round(time.time() - t0), "s", flush=True)
        if ok == want_ok:
            return tr, v
    return None, None


succ = [r for r in rows if r["success"]] + [r for r in rows if r["lenient"] and not r["success"]]
fail = [r for r in rows if r.get("lifted") and not r.get("transported")] + [r for r in rows if not r["lenient"] and not (r.get("lifted") and not r.get("transported"))]
cases = []
for name, cands, want in (("success", succ, True), ("failure", fail, False)):
    tr, v = pick(cands, want)
    if tr is None:
        print("no", name, "case reproduced", flush=True)
        continue
    ex = run(tr, False)
    print("expert", tr["i"], ex["label"], flush=True)
    cases.append((name, tr, ex, v))

def verdict(v):
    lab, off = v["label"], v["off"]
    if lab == "success":
        return "SUCCESS: king placed on the target square", (60, 200, 90)
    if lab == "lenient":
        return f"SUCCESS (lenient): on target, {off:.1f} mm off centre" if off is not None else "SUCCESS (lenient)", (60, 200, 90)
    top = lab.split("+")[0]
    why = {"lifted": "lifted the king, then lost it", "gripped": "gripped but could not lift",
           "touched": "touched the king, never grasped it", "nothing": "never touched the king",
           "transported": "carried it, but did not set it down on target"}.get(top, lab)
    extra = " (toppled)" if "toppled" in lab else (" (timed out)" if "timed_out" in lab else "")
    return "FAIL: " + why + extra, (230, 70, 60)


def column(v, k, title, who):
    n = len(v["trace"])
    i = min(k, n - 1)
    img = Image.new("RGB", (W, 40 + H + H // 2 + 60), (20, 20, 24))
    img.paste(Image.fromarray(views(v["trace"][i])), (0, 40))
    dr = ImageDraw.Draw(img)
    dr.text((10, 8), title, font=F1, fill=(255, 255, 255))
    dr.text((10, 44), "side view", font=F2, fill=(255, 255, 255))
    dr.text((10, 44 + H), "wrist camera (what the VLA sees)", font=F2, fill=(255, 255, 255))
    dr.text((W // 2 + 10, 44 + H), "overhead camera", font=F2, fill=(255, 255, 255))
    p = v["ph"][i]
    txt = PH.get(p) or (f"{p}  {who}: " + ("grasp + lift" if p == "B" else "set down + release"))
    y = 40 + H + H // 2 + 6
    if k >= n - 1:
        s, c = verdict(v)
        dr.text((10, y), s, font=F2, fill=c)
    else:
        dr.text((10, y), txt, font=F2, fill=(255, 220, 120) if p in "BD" else (200, 200, 200))
    dr.text((10, y + 28), f"t = {i / X.TICK_HZ:5.1f} s", font=F2, fill=(170, 170, 170))
    return np.asarray(img)


def card(lines, sec=4.0):
    img = Image.new("RGB", (2 * W, 40 + H + H // 2 + 60), (20, 20, 24))
    dr = ImageDraw.Draw(img)
    y = 150
    for j, s in enumerate(lines):
        dr.text((60, y), s, font=F3 if j == 0 else F2, fill=(255, 255, 255) if j else (255, 220, 120))
        y += 60 if j == 0 else 40
    return [np.asarray(img)] * int(sec * FPS)


def ffmpeg(path, frames_iter, size):
    p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{size[0]}x{size[1]}",
                          "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", path], stdin=subprocess.PIPE)
    for fr in frames_iter:
        p.stdin.write(fr.tobytes())
    p.stdin.close()
    p.wait()


parts, meta_out = [], []
for name, tr, ex, v in cases:
    src, tgt = tr["source"], tr["target"]
    head = [f"VLA {name.upper()} example: move the king {src} -> {tgt}",
            f"King sits {tr['dx_mm']:+.1f}, {tr['dy_mm']:+.1f} mm from the centre of {src}; IK hover aim error up to {NOISE:g} mm.",
            "Left, EXPERT: scripted IK grasp aimed at the true king position (the planned move).",
            "Right, VLA: same IK hover, then SmolVLA grasps (B) and sets down (D) from the wrist camera.",
            f"Same trial and same aim error on both sides. Played at {SPEED:g}x speed."]
    n = max(len(ex["trace"]), len(v["trace"]))
    ks = [int(round(f * SPEED * X.TICK_HZ / FPS)) for f in range(int(np.ceil(n / (SPEED * X.TICK_HZ / FPS))) + FPS * 2)]

    def frames():
        for fr in card(head, 6.0):
            yield fr
        for k in ks:
            yield np.concatenate([column(ex, k, "EXPERT (planned move)", "scripted"),
                                  column(v, k, "VLA (SmolVLA, wrist camera)", "SmolVLA")], axis=1)

    path = f"{OUT}/vla_{name}_{src}{tgt}.mp4"
    ffmpeg(path, frames(), (2 * W, 40 + H + H // 2 + 60))
    parts.append(path)
    meta_out.append({"case": name, "trial": tr["i"], "move": f"{src}->{tgt}", "dx_mm": tr["dx_mm"], "dy_mm": tr["dy_mm"],
                     "expert": ex["label"], "vla": v["label"], "vla_B": v["info"]["B"], "vla_D": v["info"]["D"],
                     "vla_end": v["end"], "aim_err_mm": v["aim"], "vla_final_off_mm": v["off"], "expert_final_off_mm": ex["off"]})
    print("wrote", path, flush=True)

with open(f"{OUT}/list.txt", "w") as f:
    for p in parts:
        f.write(f"file '{p}'\n")
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", f"{OUT}/list.txt", "-c", "copy",
                f"{OUT}/expert_vs_vla.mp4"], check=True)
json.dump(meta_out, open(f"{OUT}/cases.json", "w"), indent=1)
print(json.dumps(meta_out, indent=1))
print("VIDEO_DONE", flush=True)
