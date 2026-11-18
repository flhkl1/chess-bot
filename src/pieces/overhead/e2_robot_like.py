# ruff: noqa: SIM115
"""E2: false-alarm rate of the change statistic in a robot-like setting: Kripner's fixed camera, no hands, first vs last frame of an episode (arm parked in the same ready pose).
Expected change set = {source, target} (the king teleports, so not a legal chess move); d_extra = number of squares whose 3-class read (empty / white / black, from the 13-class
probabilities with T=1.5, colour slope 4 as in the rules layer) differs between the two reads beyond that set. False alarm = share of episodes with d_extra >= 1 / 2 / 3.
Variant: class probabilities averaged over the first k and last k frames (k = 3, 5; arm still parked). Fixed-camera consensus grid.   python e2_robot_like.py [tag ...]"""
import json
import sys

import numpy as np

sys.path.insert(0, "src/pieces/rules")
import move_reader as MR

SQ = [f"{'abcdefgh'[f]}{r + 1}" for r in range(8) for f in range(8)]
moves = json.load(open("data/kripner_real/meta/moves.json"))["moves"]
EPS = sorted(int(e) for e in moves if int(e) not in (20, 94))
T, COL = 1.5, 4


def cls3(A):
    P = MR.p13(A, T, COL)
    return np.stack([P[:, 0], P[:, 1:7].sum(1), P[:, 7:13].sum(1)], 1).argmax(1)


def wil(k, n, z=1.96):
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return f"{100 * p:.1f}% ({100 * (c - h):.0f}-{100 * (c + h):.0f}) [{k}/{n}]"


def table(extra_by_ep):
    out = {}
    groups = {"all 259": EPS, "source and target both on a-f": [e for e in EPS if moves[str(e)]["source"][0] in "abcdef" and moves[str(e)]["target"][0] in "abcdef"], "source or target on g-h (arm)": [e for e in EPS if moves[str(e)]["source"][0] in "gh" or moves[str(e)]["target"][0] in "gh"]}
    for g, es in groups.items():
        v = np.array([extra_by_ep[e] for e in es if e in extra_by_ep])
        out[g] = {f">= {k}": wil(int((v >= k).sum()), len(v)) for k in (1, 2, 3)}
        out[g]["mean extra squares"] = round(float(v.mean()), 2)
    return out


if __name__ == "__main__":
    res = {}
    for tag in sys.argv[1:] or ["multiset", "t2vit"]:
        d = np.load(f"results/pieces/overhead/probs_{tag}.npz")
        db = np.load(f"results/pieces/overhead/probs_{tag}_burst.npz")
        for variant in ("single", "burst3", "burst5"):
            extra = {}
            for ep in EPS:
                s, t = SQ.index(moves[str(ep)]["source"]), SQ.index(moves[str(ep)]["target"])
                try:
                    if variant == "single":
                        a, b = d[f"{ep}_first_cons"], d[f"{ep}_last_cons"]
                    else:
                        k = int(variant[-1])
                        a = np.mean([db[f"{ep}_f{i}_cons"] for i in range(k)], axis=0)
                        b = np.mean([db[f"{ep}_l{4 - i}_cons"] for i in range(k)], axis=0)
                except KeyError:
                    continue
                ch = cls3(a) != cls3(b)
                ch[[s, t]] = False
                extra[ep] = int(ch.sum())
            if extra:
                res[f"{tag}|{variant}"] = table(extra)
                print(tag, variant, json.dumps(res[f"{tag}|{variant}"]))
    json.dump(res, open("results/pieces/overhead/e2_robot_like.json", "w"), indent=1)
