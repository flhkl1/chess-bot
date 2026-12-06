"""Second half of the carry-hop 'teeth' trace (#364): with the stiff pads the held knight's slip does not depend on the hop at all (0.657 mm at a 0.4 and at 25 m/s2, dibs 9812), so the premise 'a violent hop slips more' needs a weaker grip.
Sweeps the pad friction downward (stiff pads) and prints calm vs harsh slips; JC_ROOT as in carry_teeth.py. The aim: the largest mu at which the calm hop still HOLDS (slip under the 8 mm carry limit) and the harsh hop slips MORE. Prints CM json lines."""
import os, sys, json
from pathlib import Path
ROOT = Path(os.environ.get("JC_ROOT") or Path(__file__).resolve().parents[3])
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "ik_chess/tests"))
import test_rail_carry_hop as T
from ik_chess import scene
HOPS = [(0.4, 0.07), (6.0, 0.5), (25.0, 2.0)]
for mu in ("0.05", "0.1", "0.15", "0.2", "0.3", "0.5"):
    os.environ["IK_JAW_MU"] = mu
    for a, v in HOPS:
        try:
            rec, mass = T.hop_with_held_knight(a, v, noslip=5)
        except Exception as e:                            # at a very low friction the knight cannot even be picked up ('jaw closed on nothing')
            print("CM", json.dumps(dict(mu=mu, a=a, v=v, error=f"{type(e).__name__}: {e}"[:100])), flush=True)
            continue
        print("CM", json.dumps(dict(mu=mu, a=a, v=v, slip_mm=round(rec["slip"], 3), rot_deg=round(rec["rot"], 2), held=bool(rec["held"]), moved_m=round(rec["moved_m"], 3), knight_mass_g=round(mass * 1000, 2))), flush=True)
