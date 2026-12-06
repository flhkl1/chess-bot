import json, sys, pathlib, numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import make_job as J
S = J.scene(); out = pathlib.Path(sys.argv[1]); fr = []; info = {}
import mujoco, scene_build as sb
m, d = sb.load()
for pose in ("hookup", "clear55"):
    sb.fk(m, d, sb.POSES[pose]); a = d.xanchor[m.joint("shoulder_lift").id]; b = d.xanchor[m.joint("elbow_flex").id]
    pts = np.array([np.array(S["poses"][pose][p["id"]])[:3, 3] for p in S["parts"]]); c = (pts.max(0)+pts.min(0))/2
    cam = J.cam(c, -90, 0, 0.75); fr.append(dict(out=str(out/f"inset_{pose}.png"), res=[700, 700], cam=cam, objs=J.objs(S, pose)))
    info[pose] = dict(cam=cam, a=a.tolist(), b=b.tolist())
json.dump(dict(res=[700, 700], transparent=True, frames=fr), open(out/"inset_job.json", "w")); json.dump(info, open(out/"inset_info.json", "w"))
