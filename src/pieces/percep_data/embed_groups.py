"""DINOv2-small CLS embedding + simple colour/luminance stats for one frame per group. Usage: embed_groups.py <pergroup dir>"""
import json, sys, numpy as np, torch, cv2, pathlib
from transformers import AutoModel
d = pathlib.Path(sys.argv[1]); rows = [json.loads(l) for l in open(d / 'index.jsonl')]
rows = [r for r in rows if pathlib.Path(r['local']).exists()]
m = AutoModel.from_pretrained('facebook/dinov2-small').eval()
mean = np.array([0.485, 0.456, 0.406]); std = np.array([0.229, 0.224, 0.225])
E, S = [], []
for i in range(0, len(rows), 16):
    ims = []
    for r in rows[i:i + 16]:
        im = cv2.imread(r['local']); g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
        lab = cv2.cvtColor(im, cv2.COLOR_BGR2LAB)
        S.append(dict(L_mean=float(g.mean()), L_p5=float(np.percentile(g, 5)), L_p95=float(np.percentile(g, 95)), L_std=float(g.std()),
                      a=float(lab[..., 1].mean() - 128), b=float(lab[..., 2].mean() - 128), W=im.shape[1], H=im.shape[0]))
        x = cv2.resize(cv2.cvtColor(im, cv2.COLOR_BGR2RGB), (224, 224)) / 255.0
        ims.append(((x - mean) / std).transpose(2, 0, 1))
    with torch.no_grad():
        o = m(pixel_values=torch.tensor(np.stack(ims), dtype=torch.float32))
    E.append(o.last_hidden_state[:, 0].numpy())
E = np.concatenate(E); E /= np.linalg.norm(E, axis=1, keepdims=True)
np.save(d / 'emb.npy', E)
with open(d / 'stats.jsonl', 'w') as f:
    for r, s in zip(rows, S): f.write(json.dumps({**r, **s}) + '\n')
print(E.shape)
