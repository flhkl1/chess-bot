"""v2 exports for the viewer: print plates (from the packed 3MFs), motion traces, the simul table scene.
Called by export_viewer.main() as add_all(scene_json, out, model, args); every part is written under `out` (a temp dir the exporter swaps in)."""
from __future__ import annotations

import re
import zipfile
from pathlib import Path

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[2]
KIT = ROOT / "hardware" / "so101_extended_print"
PACKED = KIT / "slicer" / "bambu_x1c_projects" / "PLA_packed"
PART_ID = {"forearm": "forearm", "bracket": "shoulder_bracket", "upper_arm": "upper_arm"}
LABEL = {"forearm": "Forearm +150", "bracket": "Shoulder bracket + spring post", "upper_arm": "Upper arm +140", "shoe_L": "C-clamp shoe (L)", "shoe_R": "C-clamp shoe (R)",
         "camera_mount": "Wrist camera mount (optional spare)", "gauge_0": "Fit gauge 0", "gauge_tight_1": "Fit gauge tight"}


def _meshes(z, path):
    s = z.read(path.lstrip("/")).decode()
    out = {}
    for m in re.finditer(r'<object id="(\d+)"[^>]*>(.*?)</object>', s, re.S):
        v = np.array([[float(x) for x in t] for t in re.findall(r'<vertex x="([^"]+)" y="([^"]+)" z="([^"]+)"', m.group(2))])
        f = np.array([[int(x) for x in t] for t in re.findall(r'<triangle v1="(\d+)" v2="(\d+)" v3="(\d+)"', m.group(2))])
        out[m.group(1)] = (v, f)
    return out


def _mat(t):
    a = [float(x) for x in t.split()]
    return np.array(a[:9]).reshape(3, 3), np.array(a[9:12])


def plates(out: Path):
    """Each packed plate as bed-frame GLBs (metres, Z up, bed origin at the front-left corner), exactly as sliced: the 3MF item transforms."""
    res = []
    for f in sorted(PACKED.glob("*.3mf")):
        z = zipfile.ZipFile(f)
        s = z.read("3D/3dmodel.model").decode()
        cfg = z.read("Metadata/model_settings.config").decode()
        names = {m.group(1): m.group(2) for m in re.finditer(r'<object id="(\d+)"[^>]*>\s*<metadata key="name" value="([^"]+)"', cfg)}
        objs = {m.group(1): m.group(2) for m in re.finditer(r'<object id="(\d+)"[^>]*>(.*?)</object>', s, re.S)}
        items = []
        for it in re.finditer(r'<item objectid="(\d+)"[^>]*transform="([^"]+)"', s):
            oid, (M, t) = it.group(1), _mat(it.group(2))
            best = None
            for c in re.finditer(r'<component p:path="([^"]+)" objectid="(\d+)"[^>]*transform="([^"]+)"', objs[oid]):
                v, fc = _meshes(z, c.group(1))[c.group(2)]
                Mc, tc = _mat(c.group(3))
                if best is None or len(fc) > len(best[1]):
                    best = ((v @ Mc + tc) @ M + t, fc)
            nm = names.get(oid, oid)
            v, fc = best
            fn = f"plates/{f.stem}__{nm}.glb"
            (out / "plates").mkdir(exist_ok=True)
            trimesh.Trimesh(vertices=(v * 0.001).astype(np.float32), faces=fc, process=False).export(out / fn, file_type="glb")
            items.append(dict(name=nm, label=LABEL.get(nm, nm), part_id=PART_ID.get(nm), glb=fn, bbox_mm=[v.min(0).round(1).tolist(), v.max(0).round(1).tolist()]))
        res.append(dict(id=f.stem, file=str(f.relative_to(ROOT)), items=items))
    return res


def add_all(sc, out, model, args):
    sc["plates"] = plates(out)
    try:
        import export_traces
        export_traces.add_all(sc, out, model, args)
    except ImportError:
        pass
