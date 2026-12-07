"""How many pieces does a side capture in a real game? (graveyard slots needed; PR #315, #324.) Streams a Lichess open-database PGN (zstd) from stdin, counts the captures of each side from the SAN ('x' in a move, en passant and
promotion captures included) and reports median / 90th / 99th percentile of the captures by the winning side, by both sides, and P(captures > c). Usage: zstd -dc FILE | python capture_stats.py [MAXGAMES]"""
import sys, re, json
import numpy as np
mx = int(sys.argv[1]) if len(sys.argv) > 1 else 10 ** 9
res, plies, caps_w, caps_b, term, welo = [], [], [], [], [], []
hdr, mv = {}, []
n = 0
def flush():
    global hdr, mv
    if "Result" in hdr and mv:
        text = " ".join(mv)
        text = re.sub(r"\{[^}]*\}", " ", text)
        toks = [t for t in re.split(r"\s+", text) if t and not re.match(r"^\d+\.(\.\.)?$", t) and t not in ("1-0", "0-1", "1/2-1/2", "*") and not re.match(r"^\d+\.\.\.$", t)]
        toks = [re.sub(r"^\d+\.+", "", t) for t in toks]
        toks = [t for t in toks if t and not t.startswith("$")]
        cw = sum(1 for i, t in enumerate(toks) if "x" in t and i % 2 == 0)
        cb = sum(1 for i, t in enumerate(toks) if "x" in t and i % 2 == 1)
        res.append(hdr["Result"]); plies.append(len(toks)); caps_w.append(cw); caps_b.append(cb); term.append(hdr.get("Termination", ""))
    hdr, mv = {}, []
for line in sys.stdin:
    line = line.rstrip("\n")
    if line.startswith("["):
        if mv:
            flush(); n += 1
            if n >= mx:
                break
        m = re.match(r'\[(\w+) "(.*)"\]', line)
        if m:
            hdr[m.group(1)] = m.group(2)
    elif line.strip():
        mv.append(line)
flush()
res = np.array(res); plies = np.array(plies); cw = np.array(caps_w); cb = np.array(caps_b)
def rep(mask, label):
    win = np.where(res[mask] == "1-0", cw[mask], np.where(res[mask] == "0-1", cb[mask], np.nan))
    win = win[~np.isnan(win)]
    both = np.r_[cw[mask], cb[mask]]
    q = lambda a: dict(median=float(np.median(a)), p90=float(np.percentile(a, 90)), p99=float(np.percentile(a, 99)), max=float(a.max()), n=int(len(a)))
    out = dict(label=label, games=int(mask.sum()), winning_side=q(win), both_sides=q(both),
               p_overflow_both={str(c): round(float((both > c).mean()), 4) for c in (4, 6, 8, 10, 12, 14, 15, 16)},
               p_overflow_winner={str(c): round(float((win > c).mean()), 4) for c in (4, 6, 8, 10, 12, 14, 15, 16)})
    print("CS", json.dumps(out), flush=True)
rep(plies >= 0, "all games parsed")
rep(plies >= 20, "games of 10+ moves each (>= 20 plies)")
rep((plies >= 20) & (np.array(term) == "Normal"), "10+ moves, normal termination (mate, resignation, draw; no time forfeit)")
rep((plies >= 40) , "games of 20+ moves each")
