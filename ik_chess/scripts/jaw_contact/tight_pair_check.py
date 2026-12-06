"""#336 (b) / #364: does test_twin's tight pair pass for the right reason on the flip? Runs the test's own body (twin from test_twin._build_twin, the same offsets) and prints what the planner did:
the move WITHOUT any adjust (plan_move with the tight offsets), then plan_adjust_first: which square was re-centred (the mover e7 or the neighbour d7), the re-centre plan, and the move plan that starts from the re-centre's end pose.
Run twice in one process: with the scene default (stiff pads, mu 0.8 from calib) and with the old soft jaw (scene.JAW_CONTACT = SOFT_JAW_CONTACT). Prints TP json lines."""
import sys, os, json
from pathlib import Path
import numpy as np, chess
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "ik_chess/real/tests")); sys.path.insert(0, str(ROOT / "ik_chess/real")); sys.path.insert(0, str(ROOT / "ik_chess/tests"))
import test_twin as T
from ik_chess import scene

def run(label):
    twin = T._build_twin()
    b = chess.Board(); b.push_uci("e2e4")
    off = {"e7": twin.L.square_xy("e7") + np.array([0.0045, -0.002]), "d7": twin.L.square_xy("d7") + np.array([0.003, 0.002])}
    mv = chess.Move.from_uci("e7e5")
    plain = T._build_twin().plan_move(b, mv, twin.ready_q(), off)          # the move with the tight offsets and NO adjust
    adj, plan, sq = twin.plan_adjust_first(b, mv, twin.ready_q(), off)
    out = dict(variant=label, jaw_mu=twin.w.jaw_mu, jaw_contact_solimp=twin.w.jaw_contact["solimp"], move_without_adjust=dict(ok=bool(plain.ok), why=str(plain.why)[:140], name=plain.name),
               adjust_found=adj is not None)
    if adj is not None:
        out.update(recentred_square=sq, mover="e7", recentred_is_the_mover=(sq == "e7"), adjust=dict(name=adj.name, ok=bool(adj.ok), n_ticks=int(len(adj.traj))), move_after_adjust=dict(name=plan.name, ok=bool(plan.ok), n_ticks=int(len(plan.traj))),
                   move_starts_at_the_adjust_end_pose=bool(np.allclose(np.asarray(plan.traj[0])[:5], np.asarray(adj.traj[-1])[:5], atol=1e-3)),
                   offsets_mm={k: [round(float(x) * 1000, 2) for x in (np.asarray(v) - twin.L.square_xy(k))] for k, v in off.items()})
    print("TP", json.dumps(out), flush=True)

run("scene default (stiff pads, calib friction)")
scene.JAW_CONTACT = scene.SOFT_JAW_CONTACT
run("old soft jaw contact, friction 0.8")
os.environ["IK_JAW_MU"] = "0.3"
run("main's old default: soft jaw contact, friction 0.3")
