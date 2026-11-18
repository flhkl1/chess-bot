# ruff: noqa
"""Build src/views/viewcrafter_colab.ipynb (embeds src/views/vc_driver.py).  python src/views/make_notebook.py"""

import json

DRIVER = open("src/views/vc_driver.py").read()


def md(t):
    return {"cell_type": "markdown", "metadata": {}, "source": t.strip("\n").splitlines(True)}


def code(t):
    return {"cell_type": "code", "metadata": {}, "execution_count": None, "outputs": [], "source": t.strip("\n").splitlines(True)}


cells = []
cells.append(md("""
# ViewCrafter sample views for the chess project (phase 1, ~6 training photos x 7 target cameras)

**What this does.** For each uploaded ChessReD2K *training* photo it generates 25-frame ViewCrafter clips towards 7 target cameras
(+20 deg elevation, about 80 deg = near overhead, -15 deg, azimuth +-45 deg, +-90 deg), saves every frame with the camera ViewCrafter used and
the chess-board labels (board plane fitted to the DUSt3R point cloud, corners projected through each frame's camera), and appends a
progress line to `My Drive/chess_views/out/progress.txt`. **Press Run all; nothing needs typing after the Drive consent pop-up.**

**Files.** Inputs: `My Drive/chess_views/inputs/<id>.jpg` + `<id>.json`. Outputs: `My Drive/chess_views/out/p<id>/<target>/frame_XX.png`, `labels.json`, `pcd0.ply`.

**Licences (checked, nothing is accepted for you).** ViewCrafter code Apache-2.0; `Drexubery/ViewCrafter_25_512` weights Apache-2.0, not gated
(Hugging Face model card). **DUSt3R weights (needed by ViewCrafter) are CC BY-NC-SA 4.0 = non-commercial only**; the DUSt3R download is therefore
skipped unless you set `I_AGREE_DUST3R_CC_BY_NC_SA = True` in the next cell (course use only; generated views must not be redistributed commercially).
ChessReD (the source photos) is CC BY-NC-SA 4.0: do not publish the photos or generated views.

**Time.** About 50 s per 25-frame clip for ViewCrafter_25_512 on an A100 (ViewCrafter README), 120 s for the 1024x576 model, plus about 1-2 min per photo for
DUSt3R and ~15-25 min of one-off set-up (Python 3.9 environment, PyTorch 1.13.1, PyTorch3D wheel, 10 GB of weights). Default: 6 photos x 7 targets = 42 clips = about 35 min of generation, about 1 h in total.
**Status: written without being able to run it (no GPU / Colab access where it was authored); the set-up cells are the most likely to need a fix. The driver's geometry helpers have a unit test (`--selftest`, run in cell 5).**
"""))
cells.append(code("""
# Cell 1: mount Drive FIRST (click the consent pop-up), then settings. Nothing after this needs input.
from google.colab import drive
drive.mount('/content/drive')

I_AGREE_DUST3R_CC_BY_NC_SA = False   # set True to let this notebook download the DUSt3R weights (CC BY-NC-SA 4.0, non-commercial)
USE_FULL_RES_MODEL = False           # True: ViewCrafter_25 at 1024x576 (23.5 GB, only used if >= 36 GB VRAM is free)
N_PHOTOS = 6                         # photos to process (inputs/ holds up to 10)
SEED = 123
ROOT = '/content/drive/MyDrive/chess_views'
"""))
cells.append(code("""
# Cell 2: GPU check, model choice, run-time estimate
import subprocess, os, json
def sh(cmd, **kw):
    print('$', cmd if isinstance(cmd, str) else ' '.join(cmd), flush=True)
    r = subprocess.run(cmd, shell=isinstance(cmd, str), **kw)
    if r.returncode: raise RuntimeError(f'command failed ({r.returncode}): {cmd}')
q = subprocess.run('nvidia-smi --query-gpu=name,memory.total,memory.free --format=csv,noheader,nounits', shell=True, capture_output=True, text=True).stdout.strip()
print('GPU:', q)
name, tot, free = [x.strip() for x in q.split(',')][:3]
free_gb = float(free) / 1024
MODEL = '25' if (USE_FULL_RES_MODEL and free_gb >= 36) else '25_512'   # below ~24 GB free: always the 512 model (13.8 GB)
n_clips = N_PHOTOS * 7
sec = 50 if MODEL == '25_512' else 120
print(f'free VRAM {free_gb:.1f} GB -> model ViewCrafter_{MODEL}; {n_clips} clips x ~{sec}s = ~{n_clips*sec/60:.0f} min generation (+ DUSt3R + set-up ~25 min)')
os.makedirs(f'{ROOT}/out', exist_ok=True)
with open(f'{ROOT}/out/progress.txt', 'a') as f: f.write(f'NOTEBOOK STARTED gpu={q} model={MODEL} clips={n_clips}\\n')
inputs = sorted(p for p in os.listdir(f'{ROOT}/inputs') if p.endswith('.json'))
print(len(inputs), 'input photos found:', inputs[:12])
assert inputs, 'no inputs in chess_views/inputs'
"""))
cells.append(code("""
# Cell 3: Python 3.9 environment for ViewCrafter (torch 1.13.1 + PyTorch3D 0.7.3 wheel; py39_cu117_pyt1131 has no 0.7.5)
def sh(cmd):  # capture output so failures show stdout/stderr (Colab hides child-process stderr otherwise)
    print('$', cmd, flush=True)
    r = subprocess.run(cmd, shell=True, capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(f'command failed ({r.returncode}): {cmd}\\n--- stdout tail ---\\n{r.stdout[-3000:]}\\n--- stderr tail ---\\n{r.stderr[-3000:]}')
    return r
sh('pip -q install uv huggingface_hub')
PY = '/content/vc_env/bin/python'
if not os.path.exists(PY):
    sh('uv venv --python 3.9 /content/vc_env')
sh(f'uv pip install --python {PY} torch==1.13.1+cu117 torchvision==0.14.1+cu117 --extra-index-url https://download.pytorch.org/whl/cu117')
sh(f'uv pip install --python {PY} --no-deps https://dl.fbaipublicfiles.com/pytorch3d/packaging/wheels/py39_cu117_pyt1131/pytorch3d-0.7.3-cp39-cp39-linux_x86_64.whl')
sh(f'uv pip install --python {PY} "setuptools<70" fvcore iopath av decord einops==0.6.1 imageio==2.27.0 imageio-ffmpeg==0.4.8 kornia matplotlib moviepy==1.0.3 numpy==1.23.5 open-clip-torch==2.17.1 opencv-python-headless Pillow==9.4.0 pytorch-lightning==1.9.3 PyYAML roma==1.5.0 scikit-image scikit-learn scipy timm==0.6.13 tqdm transformers==4.28.1 trimesh==4.4.3 omegaconf==2.3.0')
"""))
cells.append(code("""
# Cell 4: ViewCrafter code + weights (Apache-2.0, not gated) + DUSt3R weights (only with your explicit flag)
import os, re
os.chdir('/content')
if not os.path.exists('/content/ViewCrafter'):
    sh('git clone --recursive https://github.com/Drexubery/ViewCrafter.git')
os.chdir('/content/ViewCrafter')
sha = subprocess.run('git rev-parse HEAD', shell=True, capture_output=True, text=True).stdout.strip()
print('ViewCrafter commit', sha)
os.makedirs('checkpoints', exist_ok=True)
from huggingface_hub import hf_hub_download
repo = 'Drexubery/ViewCrafter_25_512' if MODEL == '25_512' else 'Drexubery/ViewCrafter_25'
p = hf_hub_download(repo_id=repo, filename='model.ckpt', local_dir='checkpoints')
print('weights', p, os.path.getsize(p) / 2**30, 'GiB')
if not I_AGREE_DUST3R_CC_BY_NC_SA:
    raise SystemExit('Stopped: set I_AGREE_DUST3R_CC_BY_NC_SA = True in Cell 1 if you accept the DUSt3R CC BY-NC-SA 4.0 (non-commercial) weights, then Run all again.')
if not os.path.exists('checkpoints/DUSt3R_ViTLarge_BaseDecoder_512_dpt.pth'):
    sh('wget -q https://download.europe.naverlabs.com/ComputerVision/DUSt3R/DUSt3R_ViTLarge_BaseDecoder_512_dpt.pth -P checkpoints/')
# 512 model: the repo hard-codes 576x1024 for the point-cloud render / reference image; make them follow --height/--width
src = open('viewcrafter.py').read()
if MODEL == '25_512':
    assert src.count('size=(576, 1024)') >= 1
    src = src.replace('size=(576, 1024)', 'size=(self.opts.height, self.opts.width)')
    old = "img_ori = (images[0]['img_ori'].squeeze(0).permute(1,2,0)+1.)/2. # [576,1024,3] [0,1]"
    assert old in src
    src = src.replace(old, old + "\\n        img_ori = F.interpolate(img_ori.permute(2,0,1)[None], size=(self.opts.height, self.opts.width), mode='bilinear', align_corners=False)[0].permute(1,2,0)")
    open('viewcrafter.py', 'w').write(src)
    print('patched viewcrafter.py for 320x512')
"""))
DRV_CELL = "%%writefile /content/ViewCrafter/vc_driver.py\n" + DRIVER
cells.append(code(DRV_CELL))
cells.append(code("""
# Cell 5: unit test of the label geometry, then copy inputs locally and run everything (progress.txt on Drive after every clip)
import shutil, time
PY = '/content/vc_env/bin/python'
sh(f'cd /content/ViewCrafter && MPLBACKEND=Agg {PY} vc_driver.py --inputs x --out y --selftest')
shutil.rmtree('/content/in', ignore_errors=True); shutil.copytree(f'{ROOT}/inputs', '/content/in')
json.dump({'gpu': q, 'model': MODEL, 'viewcrafter_sha': sha, 'seed': SEED, 'n_photos': N_PHOTOS, 'note': 'chess phase-1 sample views'}, open(f'{ROOT}/out/run_info.json', 'w'))
t0 = time.time()
r = subprocess.run(f'cd /content/ViewCrafter && MPLBACKEND=Agg {PY} -u vc_driver.py --inputs /content/in --out {ROOT}/out --model {MODEL} --n_photos {N_PHOTOS} --seed {SEED} > {ROOT}/out/driver.log 2>&1', shell=True)
print(open(f'{ROOT}/out/driver.log').read()[-3000:])
print('driver exit code', r.returncode, f'{(time.time()-t0)/60:.1f} min')
if r.returncode:
    with open(f'{ROOT}/out/progress.txt', 'a') as f: f.write(f'DRIVER EXIT {r.returncode}\\n')
"""))
cells.append(code("""
# Cell 5b (BULK run, can be run alone in the same session): inputs from ROOT/inputs_bulk, outputs to ROOT/out_bulk, same progress.txt format; resumable
# (clips whose labels.json exists are skipped). Each input JSON has a "targets" list. About 60 s per clip on an A100.
import shutil, time, subprocess
PY = '/content/vc_env/bin/python'
subprocess.run('pkill -f vc_driver.py', shell=True)  # stop a leftover driver from an earlier cell
os.makedirs(f'{ROOT}/out_bulk', exist_ok=True)
shutil.rmtree('/content/in_bulk', ignore_errors=True); shutil.copytree(f'{ROOT}/inputs_bulk', '/content/in_bulk')
n_in = len([p for p in os.listdir('/content/in_bulk') if p.endswith('.json')])
t0 = time.time()
r = subprocess.run(f'cd /content/ViewCrafter && MPLBACKEND=Agg {PY} -u vc_driver.py --inputs /content/in_bulk --out {ROOT}/out_bulk --model {MODEL} --n_photos {n_in} --seed {SEED} >> {ROOT}/out_bulk/driver.log 2>&1', shell=True)
print('bulk driver exit code', r.returncode, f'{(time.time()-t0)/60:.1f} min')
print(open(f'{ROOT}/out_bulk/driver.log').read()[-2000:])
"""))
cells.append(code("""
# Cell 6: summary + inline preview (first / middle / last frame of each clip with the projected grid)
import glob, json, numpy as np, matplotlib
import matplotlib.pyplot as plt
from PIL import Image
labs = sorted(glob.glob(f'{ROOT}/out/p*/*/labels.json'))
print(len(labs), 'clips with labels')
for lp in labs[:6]:
    L = json.load(open(lp)); d = os.path.dirname(lp)
    print(os.path.relpath(d, ROOT + '/out'), 'selfcheck_px(render res)', round(L['selfcheck_px_render'], 2), 'signs', L['signs'], 'plane inliers', L['plane']['inliers'])
for lp in labs[:4]:
    L = json.load(open(lp)); d = os.path.dirname(lp)
    fig, ax = plt.subplots(1, 3, figsize=(15, 3))
    for a_, k in zip(ax, (0, 12, 24)):
        im = Image.open(f'{d}/frame_{k:02d}.png'); a_.imshow(im)
        g = np.array(L['frames'][k]['grid'])
        for i in range(9):
            a_.plot(g[i, :, 0], g[i, :, 1], 'r', lw=.8); a_.plot(g[:, i, 0], g[:, i, 1], 'r', lw=.8)
        a_.set_title(f"{os.path.basename(os.path.dirname(d))} {L['target']} frame {k}"); a_.axis('off')
    plt.show()
with open(f'{ROOT}/out/progress.txt', 'a') as f: f.write('NOTEBOOK CELL 6 FINISHED\\n')
"""))
nb = {"cells": cells, "metadata": {"colab": {"provenance": [], "gpuType": "A100", "machine_shape": "hm", "name": "viewcrafter_colab.ipynb"}, "accelerator": "GPU",
                                   "kernelspec": {"name": "python3", "display_name": "Python 3"}, "language_info": {"name": "python"}}, "nbformat": 4, "nbformat_minor": 0}
json.dump(nb, open("src/views/viewcrafter_colab.ipynb", "w"), indent=1)
print("wrote notebook with", len(cells), "cells")
