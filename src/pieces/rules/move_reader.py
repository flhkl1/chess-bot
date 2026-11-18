# ruff: noqa: SIM115
"""Part 2 (issue #7): rules-layer prototype. Given the KNOWN position at t (FEN placement; side to move from the ply parity, castling rights = king and rook on their home squares,
en passant captures allowed for any pawn that could have just been double-pushed) and the frame at t+1, score every legal move by the log-likelihood of that frame under the 13-class
square probabilities and take the argmax. 13-class probabilities = [P(empty), P(type k) * P(white), P(type k) * P(black)], with temperature T on the type probabilities and a logistic
colour model on the lum head, both fitted on TRAIN-split videos only. Orientation: frame t's rotation from its known position (occupancy agreement), frame t+1's from corner alignment with
frame t (the board stays where it is). 'Unexplained change' flag: gap = LL(unconstrained per-square argmax) - LL(best legal move); threshold = the q-quantile of the gap on true moves of the
TRAIN videos. python-chess is used with chess960=True castling handling.   python move_reader.py"""
import glob
import json
import os
import pickle
import sys
from collections import defaultdict

import chess
import numpy as np

sys.path.insert(0, "src/pieces/multiset")
from label_frames import fen_labels

M = "data/pieces/multiset"
RP = "results/pieces/rules"
CH = "PNBRQKpnbrqk"


def board_from(fen_place, ply):
    b = chess.Board(None, chess960=True)
    b.set_board_fen(fen_place)
    b.turn = chess.WHITE if ply % 2 == 0 else chess.BLACK
    rights = 0
    for col, ksq, rooks in ((chess.WHITE, chess.E1, (chess.A1, chess.H1)), (chess.BLACK, chess.E8, (chess.A8, chess.H8))):
        if b.piece_at(ksq) == chess.Piece(chess.KING, col):
            for r in rooks:
                if b.piece_at(r) == chess.Piece(chess.ROOK, col):
                    rights |= chess.BB_SQUARES[r]
    b.castling_rights = rights
    return b


def legal_moves(b):
    mv = list(b.legal_moves)
    # en passant: any capture of a pawn that stands on its double-push square with an adjacent own pawn
    seen = {m for m in mv}
    rank_opp = 4 if b.turn == chess.WHITE else 3  # rank index of the pawn that just moved (black pawn on rank 5 when white to move)
    for f in range(8):
        sq = chess.square(f, rank_opp)
        p = b.piece_at(sq)
        if p and p.piece_type == chess.PAWN and p.color != b.turn:
            ep = chess.square(f, rank_opp + (1 if b.turn == chess.WHITE else -1))
            if b.piece_at(ep) is None:
                b2 = b.copy(stack=False)
                b2.ep_square = ep
                for m in b2.legal_moves:
                    if b2.is_en_passant(m) and m not in seen:
                        mv.append(m)
                        seen.add(m)
    return mv


def labels_of(b):
    y = np.zeros(64, int)
    for s, p in b.piece_map().items():
        y[s] = CH.index(p.symbol()) + 1
    return y


def p13(A, T, a, bmid=0.475):
    """A (64,8): [7 type probs, lum] -> (64,13) probabilities"""
    pt = np.clip(A[:, :7].astype(np.float64), 1e-6, 1)
    pt = np.exp(np.log(pt) / T)
    pt /= pt.sum(1, keepdims=True)
    pw = 1 / (1 + np.exp(-a * (A[:, 7].astype(np.float64) - bmid)))
    out = np.zeros((64, 13))
    out[:, 0] = pt[:, 0]
    out[:, 1:7] = pt[:, 1:7] * pw[:, None]
    out[:, 7:13] = pt[:, 1:7] * (1 - pw)[:, None]
    return np.clip(out, 1e-9, 1)


def load_pairs(src, split, videos=None):
    rows = {}
    for ln in open(f"{M}/rows/{src}/data/{split}.jsonl"):
        r = json.loads(ln)
        rows[r["id"]] = r
    pk = pickle.load(open(f"{RP}/{src}_{split}.pkl", "rb"))
    by = defaultdict(list)
    for i, r in rows.items():
        if i in pk and (videos is None or r["video_id"] in videos):
            by[(r["video_id"], r["game"])].append(r)
    pairs = []
    for k, v in by.items():
        v.sort(key=lambda r: r["ply"])
        for a, b in zip(v, v[1:]):
            pairs.append((a, b, pk[a["id"]], pk[b["id"]]))
    return pairs


def rot_t(rec, fen, T):
    """rotation k of frame t from the known position (occupancy agreement)"""
    occ = labels_of_fen(fen) > 0
    ag = [int(((1 - rec["A"][k][:, 0].astype(float) > 0.5) == occ).sum()) for k in range(4)]
    return int(np.argmax(ag)), max(ag)


def labels_of_fen(fen):
    return fen_labels(fen)


def rot_next(rec_t, k_t, rec_n):
    ref = np.roll(rec_t["rolled"], -k_t, axis=0)
    d = [np.linalg.norm(np.roll(rec_n["rolled"], -k, axis=0) - ref, axis=1).sum() for k in range(4)]
    return int(np.argmin(d))


def score_pair(a, b, ra, rb, T, col_a, free_rotation=False):
    """returns dict(top1_ok, legal_n, best_ll, free_ll, gap, board_ok, k_agree)"""
    if ra is None or rb is None:
        return {"fail": "no_board"}
    ply = a["ply"]
    kt, agt = rot_t(ra, a["fen"], T)
    ks = [rot_next(ra, kt, rb)] if not free_rotation else range(4)
    bd = board_from(a["fen"], ply)
    mv = legal_moves(bd)
    Y = []
    for m in mv:
        b2 = bd.copy(stack=False)
        b2.push(m)
        Y.append(labels_of(b2))
    Y = np.array(Y)
    target = fen_labels(b["fen"])
    best = None
    for kn in ks:
        P = p13(rb["A"][kn], T, col_a)
        lp = np.log(P)
        ll = lp[np.arange(64)[None, :], Y].sum(1)
        i = int(ll.argmax())
        unc = lp.max(1).sum()
        cand = (float(ll[i]), i, float(unc), int(P.argmax(1).tolist() == target.tolist()), kn)
        if best is None or cand[0] > best[0]:
            best = cand
    ll, i, unc, board_ok, kn = best
    return {"top1_ok": bool((Y[i] == target).all()), "legal_n": len(mv), "best_ll": ll, "unc_ll": unc, "gap": unc - ll, "board_ok": bool(board_ok), "k_t_agree": agt, "true_in_legal": bool((Y == target).all(1).any())}


if __name__ == "__main__":
    pass
