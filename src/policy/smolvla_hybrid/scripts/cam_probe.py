import os, sys, json, time, shutil
os.environ.update(SO101_ARM="ext", MUJOCO_GL="egl", PYOPENGL_PLATFORM="egl")
sys.path.insert(0, "/content/vla-chess")
os.chdir("/content/vla-chess")
import numpy as np, mujoco, torch, torchvision
from PIL import Image
import model as M
from arm import mapping as J
from chess import task as T
from chess.real import phases
from chess.real.eval_schedule import generate
from chess.sim import expert as X, hybrid as H, scene

OUT = "/content/cam_probe"
os.makedirs(OUT, exist_ok=True)
W, HT, R = 384, 216, 20.0
mdl, meta = scene.build(cam_w=W, cam_h=HT)
ren = mujoco.Renderer(mdl, height=HT, width=W)
pl = phases.Planner(scene.BOARD_POSE_JSON, pose_ok=X.self_clearance(mdl, meta))
cam = mdl.camera(scene.WRIST_CAM).id
yaw = meta["board_pose"][2]
k = meta["king_qposadr"]


def sample(n, seed):
    trials = generate("hard", n, seed, "e4", scene.BOARD_POSE_JSON)["trials"]
    rng = np.random.default_rng(seed)
    d = mujoco.MjData(mdl)
    xs, ys, rows = [], [], []
    t0 = time.time()
    for i, tr in enumerate(trials):
        src, tgt = T.cell_from_name(tr["source"]), T.cell_from_name(tr["target"])
        off = (tr["dx_mm"] / 1000.0, tr["dy_mm"] / 1000.0)
        d.qpos[:] = meta["qpos_ready"]
        px, py = scene.cell_world(src, meta["board_pose"], *off)
        d.qpos[k:k + 7] = [px, py, T.BOARD_TOP + 0.001, 1, 0, 0, 0]
        try:
            roll = pl.move_roll(src, tgt)
            hv = pl.hover(src, off=off, roll=roll)
            ha = H.safe_hover(pl, src, off, H.draw_noise(rng, R), roll, seed=hv.q)
        except RuntimeError:
            continue
        g = pl.goal(ha.q, phases.SCRIPTED_GRIP)
        d.qpos[meta["arm_qposadr"]] = J.wire_to_qpos([g[m] for m in M.MOTOR_NAMES])
        mujoco.mj_forward(mdl, d)
        ren.update_scene(d, camera=scene.WRIST_CAM)
        xs.append(ren.render().copy())
        cur = H.hover_from_wire(pl, H.wire_from_qpos(d.qpos, meta), src)
        vb = np.array(off) - np.array(cur.off[:2])
        cx = d.cam_xmat[cam].reshape(3, 3)[:, 0]
        h = np.arctan2(cx[1], cx[0]) - yaw
        c, s = np.cos(h), np.sin(h)
        ys.append([1000 * (c * vb[0] + s * vb[1]), 1000 * (-s * vb[0] + c * vb[1])])
        rows.append([tr["source"], round(cur.z * 1000, 1)])
        if i % 500 == 0:
            print("sample", seed, i, round(time.time() - t0), "s", flush=True)
    return np.stack(xs), np.array(ys, np.float32), rows


Xtr, Ytr, _ = sample(5000, 101)
Xte, Yte, Rte = sample(1000, 202)
r = np.linalg.norm(Yte, axis=1)
print("data", Xtr.shape, Xte.shape, "zero-guess err", round(float(r.mean()), 2), "mm", flush=True)

dev = "cuda"
torch.backends.cudnn.benchmark = True
net = torchvision.models.resnet18(weights="IMAGENET1K_V1")
net.fc = torch.nn.Linear(512, 2)
net = net.to(dev).to(memory_format=torch.channels_last)
mu = torch.tensor([0.485, 0.456, 0.406], device=dev).view(1, 3, 1, 1)
sd = torch.tensor([0.229, 0.224, 0.225], device=dev).view(1, 3, 1, 1)


def prep(x):
    x = torch.as_tensor(x, device=dev).permute(0, 3, 1, 2).float() / 255
    return ((x - mu) / sd).contiguous(memory_format=torch.channels_last)


def predict(xs):
    net.eval()
    out = []
    with torch.no_grad(), torch.autocast("cuda", torch.float16):
        for i in range(0, len(xs), 128):
            out.append(net(prep(xs[i:i + 128])).float().cpu().numpy() * 10)
    net.train()
    return np.concatenate(out)


EP, BS = 25, 64
nb = len(Xtr) // BS
opt = torch.optim.AdamW(net.parameters(), 1e-3, weight_decay=1e-4)
sch = torch.optim.lr_scheduler.OneCycleLR(opt, 1e-3, total_steps=EP * nb)
scaler = torch.amp.GradScaler("cuda")
rng = np.random.default_rng(0)
t0 = time.time()
for ep in range(EP):
    idx = rng.permutation(len(Xtr))
    for b in range(nb):
        j = np.sort(idx[b * BS:(b + 1) * BS])
        with torch.autocast("cuda", torch.float16):
            loss = torch.nn.functional.smooth_l1_loss(net(prep(Xtr[j])).float(), torch.as_tensor(Ytr[j], device=dev) / 10)
        opt.zero_grad(set_to_none=True)
        scaler.scale(loss).backward()
        scaler.step(opt)
        scaler.update()
        sch.step()
    if ep % 5 == 4 or ep == EP - 1:
        e = np.linalg.norm(predict(Xte) - Yte, axis=1)
        print(f"epoch {ep + 1} loss {loss.item():.4f} test err mean {e.mean():.2f} median {np.median(e):.2f} mm ({time.time() - t0:.0f}s)", flush=True)

P = predict(Xte)
e = np.linalg.norm(P - Yte, axis=1)
etr = np.linalg.norm(predict(Xtr[:1000]) - Ytr[:1000], axis=1)
rank = np.array([int(x[0][1]) for x in Rte])
res = {"n_train": len(Xtr), "n_test": len(Xte), "cam": [W, HT], "radius_mm": R,
       "zero_guess_err_mean": float(r.mean()),
       "test_err_mean": float(e.mean()), "test_err_median": float(np.median(e)),
       "test_err_p90": float(np.percentile(e, 90)), "test_err_max": float(e.max()),
       "frac_lt_2mm": float((e < 2).mean()), "frac_lt_4mm": float((e < 4).mean()),
       "train_err_mean": float(etr.mean()),
       "by_offset": {f"{a}-{b}mm": [int(((r >= a) & (r < b)).sum()), float(e[(r >= a) & (r < b)].mean())]
                     for a, b in [(0, 5), (5, 10), (10, 15), (15, 21)]},
       "by_rank": {str(q): [int((rank == q).sum()), float(e[rank == q].mean())] for q in sorted(set(rank))},
       "samples": [[Rte[i][0], [round(float(v), 1) for v in Yte[i]], [round(float(v), 1) for v in P[i]]] for i in range(8)]}
print(json.dumps(res, indent=1), flush=True)
json.dump(res, open(f"{OUT}/result.json", "w"), indent=1)
grid = np.concatenate([np.concatenate(list(Xte[q * 4:q * 4 + 4]), axis=1) for q in range(2)], axis=0)
Image.fromarray(grid).save(f"{OUT}/samples.png")
torch.save(net.state_dict(), f"{OUT}/net.pt")
D = "/content/drive/MyDrive/vla-chess-results/diag/cam_probe"
if os.path.isdir("/content/drive/MyDrive"):
    os.makedirs(D, exist_ok=True)
    for f in ("result.json", "samples.png", "net.pt"):
        shutil.copy(f"{OUT}/{f}", D)
    print("SAVED", D, flush=True)
print("PROBE_DONE", flush=True)
