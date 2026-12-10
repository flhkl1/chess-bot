"""Render STLs to small PNGs (iso + top + side), matplotlib only, no GPU.  python3 render_stl.py <stl_dir> <out_dir> [name ...]"""
import sys, pathlib, numpy as np, trimesh
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
def render(path, out):
    m = trimesh.load(path); tri = m.vertices[m.faces]; n = m.face_normals
    light = np.array([0.4, -0.5, 0.8]); light /= np.linalg.norm(light); sh = 0.35+0.65*np.clip(n@light, 0, 1)
    col = np.stack([0.55*sh+0.1, 0.65*sh+0.1, 0.9*sh, np.ones_like(sh)], 1)
    c = (m.bounds[0]+m.bounds[1])/2; r = (m.bounds[1]-m.bounds[0]).max()/2*1.02
    fig = plt.figure(figsize=(15, 5.2), dpi=80)
    for i, (el, az, t) in enumerate(((28, -55, "iso"), (90, -90, "top (+z toward viewer)"), (0, -90, "front (looking +y)"))):
        ax = fig.add_subplot(1, 3, i+1, projection="3d"); ax.add_collection3d(Poly3DCollection(tri, facecolors=col, edgecolor="none"))
        ax.set_xlim(c[0]-r, c[0]+r); ax.set_ylim(c[1]-r, c[1]+r); ax.set_zlim(c[2]-r, c[2]+r); ax.set_box_aspect((1, 1, 1)); ax.view_init(el, az); ax.set_title(t, fontsize=9)
        ax.tick_params(labelsize=6)
    e = m.bounds[1]-m.bounds[0]; fig.suptitle("%s   %.1f x %.1f x %.1f mm   watertight=%s" % (path.stem, *e, m.is_watertight), fontsize=11)
    fig.savefig(out/(path.stem+".png"), bbox_inches="tight"); plt.close(fig)
if __name__ == "__main__":
    d = pathlib.Path(sys.argv[1]); o = pathlib.Path(sys.argv[2]); o.mkdir(parents=True, exist_ok=True)
    names = sys.argv[3:] or [p.stem for p in sorted(d.glob("*.stl"))]
    for n in names: render(d/(n+".stl"), o)
