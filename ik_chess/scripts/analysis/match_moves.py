"""Per robot move of a match run (ik_chess/real/match/loop.py + hands.py events): planned / picked / placed / retries / time.
usage: python match_moves.py RUN_DIR_or_events.jsonl [--csv OUT.csv]
Events used (written by Session.event to events.jsonl as {"t", "event", ...}): fast_plan (uci, ok, plan_s, planned_motion_s, offsets, why), wrist_aim (uci, square, found, shift_mm, ...), robot_miss (uci, square: a pick closed on nothing),
robot_stuck (uci, why), robot_by_hand (uci, why), robot_move (uci, done, over_cap, ply, san, read_s, engine_s, plan_s, motion_s, total_s, retried, by_hand), board_check (what, ok, mismatch).
Columns: ply san | planned (fast_plan ok, plan s, planned motion s) | aimed (wrist looks that found the piece / looks) | picked (no robot_miss for the move, or retried once) | placed (done and no by_hand)
| retries | total s, over the 10 s cap | the board check that followed (ok / mismatch squares). Moves with no robot_move event (a crash) are listed as INCOMPLETE."""
import csv
import json
import sys
from collections import defaultdict
from pathlib import Path


def load(path):
    p = Path(path)
    p = p / "events.jsonl" if p.is_dir() else p
    return [json.loads(l) for l in p.read_text().splitlines() if l.strip()]


def moves(ev):
    by = defaultdict(lambda: dict(plans=[], looks=[], misses=[], stuck=[], hand=[], move=None, check=None))
    order, last = [], None
    for e in ev:
        k, u = e.get("event"), e.get("uci")
        if k in ("fast_plan", "wrist_aim", "robot_miss", "robot_stuck", "robot_by_hand", "robot_move") and u is not None:
            if u not in order:
                order.append(u)
            m = by[u]
            if k == "fast_plan":
                m["plans"].append(e)
            elif k == "wrist_aim":
                m["looks"].append(e)
            elif k == "robot_miss":
                m["misses"].append(e)
            elif k == "robot_stuck":
                m["stuck"].append(e)
            elif k == "robot_by_hand":
                m["hand"].append(e)
            else:
                m["move"] = e
                last = u
        elif k == "board_check" and last is not None and by[last]["check"] is None and "after" in str(e.get("what", "")):
            by[last]["check"] = e
    return order, by


def row(u, m):
    mv = m["move"]
    plan = m["plans"][-1] if m["plans"] else None
    planned = "no plan" if plan is None else ("ok %.2fs / %.1fs" % (plan.get("plan_s", 0), plan.get("planned_motion_s", 0)) if plan.get("ok") else "FAILED: " + str(plan.get("why", ""))[:60])
    looks = f"{sum(bool(l.get('found')) for l in m['looks'])}/{len(m['looks'])}"
    picked = "MISSED " + ",".join(x.get("square", "?") for x in m["misses"]) if m["misses"] else "yes"
    if mv is None:
        return [u, "", planned, looks, picked, "INCOMPLETE", len(m["misses"]), "", "", ""]
    placed = "by hand" if mv.get("by_hand") else ("yes" if mv.get("done") else "NO")
    chk = m["check"]
    chk_s = "" if chk is None else ("ok" if chk.get("ok") else "mismatch " + ",".join(str(x[0]) for x in chk.get("mismatch", [])))
    return [u, f"{mv.get('ply', '')} {mv.get('san', '')}", planned, looks, picked, placed, len(m["misses"]) + len(m["stuck"]),
            f"{mv.get('total_s', 0):.1f}" + (" OVER" if mv.get("over_cap") else ""), f"{mv.get('plan_s', 0):.2f}/{mv.get('motion_s', 0):.1f}", chk_s]


def main(argv):
    csv_out = None
    if "--csv" in argv:
        i = argv.index("--csv")
        csv_out = argv[i + 1]
        argv = argv[:i] + argv[i + 2:]
    order, by = moves(load(argv[0]))
    head = ["uci", "ply san", "planned (plan s / motion s)", "wrist looks found", "picked", "placed", "retries+stuck", "total s", "plan/motion s", "board check"]
    rows = [row(u, by[u]) for u in order]
    print(" | ".join(head))
    for r in rows:
        print(" | ".join(str(x) for x in r))
    done = [by[u]["move"] for u in order if by[u]["move"] is not None]
    print(f"\n{len(order)} moves attempted, {sum(bool(m['done']) and not m['by_hand'] for m in done)} placed by the arm, {sum(bool(m['by_hand']) for m in done)} by hand, "
          f"{sum(bool(by[u]['misses']) for u in order)} with a missed pick, {sum(bool(m['over_cap']) for m in done)} over the 10 s cap"
          + (f", median total {sorted(m['total_s'] for m in done)[len(done) // 2]:.1f} s" if done else ""))
    if csv_out:
        with open(csv_out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(head)
            w.writerows(rows)


if __name__ == "__main__":
    main(sys.argv[1:])
