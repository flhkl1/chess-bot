import json, sys, pathlib, numpy as np, trimesh
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import make_job as J
HW = pathlib.Path(__file__).resolve().parents[1]; out = pathlib.Path(sys.argv[1]); fr = []; info = {}
for key, f in (("old_upper", "Upper_arm_SO101_extended"), ("old_under", "Under_arm_SO101_extended")):
    p = HW/f"stl/superseded_extended_50mm/{f}.stl"; m = trimesh.load(p, force="mesh"); c = m.bounds.mean(0); e = float(np.linalg.norm(m.extents))*0.001; M = np.eye(4); M[:3, 3] = -c*0.001
    info[key] = [round(float(x), 1) for x in m.extents]
    fr.append(dict(out=str(out/f"th_{key}.png"), res=[360, 360], cam=J.cam((0, 0, 0), -45, 28, e*1.1), objs=[dict(id=key, stl=str(p), scale=0.001, M=M.tolist(), col=(0.6, 0.6, 0.62))]))
json.dump(dict(res=[360, 360], transparent=True, frames=fr), open(out/"old_job.json", "w")); print(info)
