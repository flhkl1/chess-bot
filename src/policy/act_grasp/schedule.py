"""The ACT grasp demo schedule (docs/act_teleop/PROTOCOL.md): generate it, split it into recording blocks, and pick
episode subsets for training.

  python src/policy/act_grasp/schedule.py generate          # rewrites docs/act_teleop/{episode,eval}_schedule.csv
  python src/policy/act_grasp/schedule.py blocks            # the 24 blocks of 10: rows, piece, colour, dataset episodes
  python src/policy/act_grasp/schedule.py coverage --round 1
  python src/policy/act_grasp/schedule.py subset --round 1 --per-block 5   # -> "[0,1,2,3,4,10,...]" for lerobot-train

Dataset episode index = CSV `episode` - 1. That holds as long as every block is recorded in CSV order into ONE dataset
and failed tries are re-recorded with Left arrow (which replaces the episode instead of adding one).
check_dataset.py verifies the episode count against the schedule.
"""

import argparse
import collections
import csv
import itertools
import random
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SCHEDULE = ROOT / "docs" / "act_teleop" / "episode_schedule.csv"
EVAL_SCHEDULE = ROOT / "docs" / "act_teleop" / "eval_schedule.csv"

TRAIN_SQUARES = ["b7", "g7", "d4", "e5", "b3", "g2"]   # b3 was b2: its IK hover is out of reach (2026-11-21)
HELDOUT_SQUARES = ["e7", "c5", "f3"]
OFFSETS = ["center", "toward arm", "away from arm", "left", "right"]
FACING = ["toward arm", "away from arm", "left", "right"]
PIECES = ["pawn", "rook", "bishop", "queen", "king", "knight"]
COLORS = ["white", "black"]
NEIGHBORS = ["left+right", "none"]
FACTORS = ["piece", "color", "square", "offset_5mm", "neighbors"]
BLOCK = 10
FIELDS = ["episode", "round", "piece", "color", "square", "offset_5mm", "knight_faces", "neighbors", "done"]


def generate(seed=180, rounds=2):
    """Each round: per piece, 5 offsets x 2 colours x 2 neighbour settings (every combination once), squares assigned
    greedily so every (piece, square), (square, offset) and (square, neighbours) pair stays balanced across rounds.
    Rows come in blocks of 10 (one piece, one colour)."""
    rng = random.Random(seed)
    psq, sqoff, sqn = collections.Counter(), collections.Counter(), collections.Counter()
    rows, ep = [], 1
    for rnd in range(1, rounds + 1):
        for piece in PIECES:
            for color in COLORS:
                combos = list(itertools.product(OFFSETS, NEIGHBORS))
                rng.shuffle(combos)
                facings = (FACING * 3)[:BLOCK]
                rng.shuffle(facings)
                for k, (off, nb) in enumerate(combos):
                    sq = min(TRAIN_SQUARES, key=lambda s: (psq[piece, s], sqoff[s, off], sqn[s, nb], rng.random()))
                    psq[piece, sq] += 1
                    sqoff[sq, off] += 1
                    sqn[sq, nb] += 1
                    rows.append({"episode": ep, "round": rnd, "piece": piece, "color": color, "square": sq,
                                 "offset_5mm": off, "knight_faces": facings[k] if piece == "knight" else "",
                                 "neighbors": nb, "done": ""})
                    ep += 1
    return rows


def generate_eval(seed=181, n_heldout=15, n_train=15):
    """Test tries (PROTOCOL.md section 7): half on held-out squares, half on training squares; pieces, colours and
    offsets cycled so every piece type and both colours appear on both kinds of square."""
    rng = random.Random(seed)
    rows = []
    for kind, squares, n in (("heldout", HELDOUT_SQUARES, n_heldout), ("train", TRAIN_SQUARES, n_train)):
        pieces = (PIECES * n)[:n]
        offs = (OFFSETS * n)[:n]
        rng.shuffle(offs)
        sq = (squares * n)[:n]
        rng.shuffle(sq)
        for i in range(n):
            p = pieces[i]
            rows.append({"trial": 0, "kind": kind, "piece": p, "color": COLORS[i % 2], "square": sq[i],
                         "offset_5mm": offs[i], "knight_faces": rng.choice(FACING) if p == "knight" else "",
                         "neighbors": NEIGHBORS[(i // 2) % 2]})
    rng.shuffle(rows)
    for i, r in enumerate(rows, 1):
        r["trial"] = i
    return rows


def write_csv(rows, path, fields=None):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields or list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def load(path=SCHEDULE):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["episode"], r["round"] = int(r["episode"]), int(r["round"])
    return rows


def dataset_index(row):
    return row["episode"] - 1


def blocks(rows):
    """[(first CSV episode, last CSV episode, piece, colour, round)] in recording order."""
    out = []
    for i in range(0, len(rows), BLOCK):
        b = rows[i:i + BLOCK]
        out.append((b[0]["episode"], b[-1]["episode"], b[0]["piece"], b[0]["color"], b[0]["round"]))
    return out


def select(rows, rounds=None):
    return [r for r in rows if rounds is None or r["round"] in rounds]


def subset(rows, per_block, labels=None):
    """The first `per_block` episodes of every block of 10, as dataset episode indices (the data-scaling check).
    `labels` ({schedule episode: dataset episode}, see recorded()) maps them for data not recorded in CSV order; rows not
    recorded yet are left out."""
    out = []
    for i in range(0, len(rows), BLOCK):
        for r in rows[i:i + BLOCK][:per_block]:
            if labels is None:
                out.append(dataset_index(r))
            elif r["episode"] in labels:
                out.append(labels[r["episode"]])
    return sorted(out)


def recorded(labels_path):
    """{schedule episode: dataset episode} from a dataset's meta/episode_labels.csv ({} if it has none yet)."""
    p = Path(labels_path)
    if not p.exists():
        return {}
    with open(p, newline="") as f:
        return {int(r["schedule_episode"]): int(r["episode_index"]) for r in csv.DictReader(f)}


def half_first(rows):
    """Recording order that covers every piece and colour early: the first half of every block of 10, then the
    second halves, round by round. A session cut short still has every piece type; the first 60 of a round are the
    data-scaling subset."""
    out = []
    for rnd in sorted({r["round"] for r in rows}):
        rr = [r for r in rows if r["round"] == rnd]
        bl = [rr[i:i + BLOCK] for i in range(0, len(rr), BLOCK)]
        out += [r for b in bl for r in b[:BLOCK // 2]] + [r for b in bl for r in b[BLOCK // 2:]]
    return out


def coverage(rows, factors=FACTORS):
    """{(factor_a, factor_b): (pairs covered, pairs possible, min count, max count)} over every pair of factors."""
    res = {}
    for a, b in itertools.combinations(factors, 2):
        va, vb = sorted({r[a] for r in rows}), sorted({r[b] for r in rows})
        c = collections.Counter((r[a], r[b]) for r in rows)
        cells = [c[(x, y)] for x in va for y in vb]
        res[(a, b)] = (sum(1 for v in cells if v), len(cells), min(cells), max(cells))
    return res


def _rounds(arg):
    return None if arg in (None, "all") else {int(x) for x in str(arg).split(",")}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("generate")
    sub.add_parser("blocks")
    c = sub.add_parser("coverage")
    c.add_argument("--round", default="1", help="1, 2, '1,2' or all")
    s = sub.add_parser("subset")
    s.add_argument("--round", default="1")
    s.add_argument("--per-block", type=int, default=5)
    s.add_argument("--labels", help="the dataset's meta/episode_labels.csv: map rows to the episodes actually recorded")
    a = ap.parse_args(argv)
    if a.cmd == "generate":
        write_csv(generate(), SCHEDULE, FIELDS)
        write_csv(generate_eval(), EVAL_SCHEDULE)
        print(f"wrote {SCHEDULE.relative_to(ROOT)} and {EVAL_SCHEDULE.relative_to(ROOT)}")
        return
    rows = load()
    if a.cmd == "blocks":
        for first, last, piece, color, rnd in blocks(rows):
            print(f"round {rnd}  CSV {first:3d}-{last:3d}  dataset episodes {first - 1:3d}-{last - 1:3d}  {color} {piece}")
    elif a.cmd == "coverage":
        sel = select(rows, _rounds(a.round))
        print(f"{len(sel)} episodes")
        for (fa, fb), (cov, tot, lo, hi) in coverage(sel).items():
            print(f"  {fa} x {fb}: {cov}/{tot} pairs, min {lo}, max {hi}")
    elif a.cmd == "subset":
        idx = subset(select(rows, _rounds(a.round)), a.per_block, recorded(a.labels) if a.labels else None)
        print("[" + ",".join(map(str, idx)) + "]")


if __name__ == "__main__":
    main()
