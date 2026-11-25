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


def simul():
    """The lean B-wood simul table (docs/SIMUL_RAIL.md 3h, hardware/simul_rail/layout_Bwood_lean.json) as data the viewer draws from primitives (mm, world Z up).
    The robot placement is the one ik_chess/scripts/rail_bwood.py uses: pan axis on the seam (y = table width / 2), base yaw -92.5 deg so the arm's +x runs along the rail
    (pan -90 deg faces row 1, +90 deg faces row 2), base 64 mm above the table top."""
    import json
    J = json.loads((ROOT / "hardware" / "simul_rail" / "layout_Bwood_lean.json").read_text())
    c = J["carriage"]
    return dict(
        source="hardware/simul_rail/layout_Bwood_lean.json", variant=J["variant"], status=J.get("status", ""),
        table=dict(J["table"], frame=J["frame_members_mm"]), beams=J["beams"], boards=J["boards"], clocks=J["clocks"], slot=J["cable_chain"]["slot"],
        carriage=dict(plate_dy=c["plate_dy"], plate_z=c["plate_z"], plate_len_mm=300.0, wheels=c["wheels"], base_height_above_table_mm=c["base_height_above_table_mm"],
                      base_yaw_deg=c["base_yaw_deg"], theta_deg=-92.5, pan_axis_offset_m=0.0388, drive=c["drive"], travel_x_mm=J["carriage_travel_x"],
                      v_max_m_s=0.07, a_max_m_s2=0.4, speed_source="ik_chess/ik_chess/geometry.py rail_v_max / rail_a_max (STS3215 + 60T GT2 loaded speed)"),
        seam_mm=J["table"]["y1"] / 2, heights=J["heights_z"], notes=["PLAN, not built: the user's wheel bench test (#229) is the go / no-go", "Roll stiffness of the wheels is unmeasured"])


def add_all(sc, out, model, args):
    sc["plates"] = plates(out)
    sc["simul"] = simul()
    try:
        import export_traces
        export_traces.add_all(sc, out, model, args)
    except ImportError:
        pass
