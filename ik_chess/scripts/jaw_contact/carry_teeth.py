"""Why does tests/test_rail_carry_hop.py::test_the_check_has_teeth_a_violent_hop_slips_more_than_the_servo_hop fail with the stiff pads? (#364 / PR #368, integ gate a4fdcde4)
The test: slip(calm hop, a 0.4 m/s2, v 0.07 m/s) vs slip(harsh hop, a 6.0, v 0.5), `harsh >= calm - 1e-6`. This prints, for several hop strengths and several pad models, the held knight's slip (mm, in the gripper frame), in-grasp rotation (deg), tilt and
whether it stayed held, so the premise ('a harder hop slips more') can be checked. JC_ROOT = the checkout to run (read-only, e.g. integ's frozen trees). Prints CT json lines."""
import os, sys, json
from pathlib import Path
ROOT = Path(os.environ.get("JC_ROOT") or Path(__file__).resolve().parents[3])
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "ik_chess/tests"))
import test_rail_carry_hop as T
from ik_chess import scene

CONFIGS = [("tree default", None, None)]
if hasattr(scene, "SOFT_JAW_CONTACT"):
    CONFIGS += [("stiff pads, mu 0.3", scene.STIFF_PAD_CONTACT, "0.3"), ("soft jaw, mu 0.8", scene.SOFT_JAW_CONTACT, "0.8"), ("soft jaw, mu 0.3 (the old default)", scene.SOFT_JAW_CONTACT, "0.3")]
HOPS = [(0.4, 0.07), (6.0, 0.5), (12.0, 1.0), (25.0, 2.0)]
default_contact = scene.JAW_CONTACT
for label, contact, mu in CONFIGS:
    scene.JAW_CONTACT = default_contact if contact is None else contact
    if mu is None:
        os.environ.pop("IK_JAW_MU", None)
    else:
        os.environ["IK_JAW_MU"] = mu
    for a, v in HOPS:
        rec, mass = T.hop_with_held_knight(a, v, noslip=5)
        print("CT", json.dumps(dict(tree=str(ROOT.name), config=label, a=a, v=v, slip_mm=round(rec["slip"], 3), rot_deg=round(rec["rot"], 2), tilt=round(rec["tilt"], 1), held=bool(rec["held"]), moved_m=round(rec["moved_m"], 3), knight_mass_g=round(mass * 1000, 2), jaw_mu=scene.jaw_mu())), flush=True)
