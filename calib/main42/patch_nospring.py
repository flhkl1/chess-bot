from pathlib import Path
import json, re
p = Path("ik_chess/ik_chess/scene.py"); s = p.read_text()
a = 'SPRING_LIFT_FLOOR_DEG = {"post": -55.0, "spring70": -7.0}\nDEFAULT_SPRING = "spring70"'
b = ('SPRING_LIFT_FLOOR_DEG = {"post": -55.0, "spring70": -7.0, "none": -50.0}   # none: 2026-12-06 00:30 Andrew REMOVED the spring; the shoulder\n'
     '                                                                         # leans back onto the mount at planner -54.45 deg (servo -78.2)\n'
     'DEFAULT_SPRING = "none"          # the CURRENT hardware (main 2026-12-06): no spring tendon in the model, floor -50 deg')
c = '    if a_.startswith("ext:") and sum(float(x) for x in a_[4:].split(",")) >= 250:\n        _add_spring(spec)'
e = ('    if a_.startswith("ext:") and sum(float(x) for x in a_[4:].split(",")) >= 250 and os.environ.get("IK_SPRING", DEFAULT_SPRING) != "none":\n'
     '        _add_spring(spec)        # the spring tendon only while one is fitted (IK_SPRING != none)')
assert s.count(a) == 1 and s.count(c) == 1, "anchors"
s = s.replace(a, b).replace(c, e)
s = s.replace('return LIFT_PLAN_LIMIT_LONG if name == "post" else float(np.radians(SPRING_LIFT_FLOOR_DEG[name]))',
              'return LIFT_PLAN_LIMIT_LONG if name == "post" else float(np.radians(SPRING_LIFT_FLOOR_DEG[name]))')
assert "import os" in s or "\nimport os" in s or "os.environ" in s
p.write_text(s); print("scene.py patched")
q = Path("calib/ik_real_long.json"); t = q.read_text()
t2 = t.replace('"shoulder_lift_min_deg": -7.0', '"shoulder_lift_min_deg": -50.0'); assert t2 != t
q.write_text(t2); print("config shoulder_lift_min_deg -7 -> -50")
