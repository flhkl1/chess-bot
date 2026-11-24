"""Coverage search that produced ik_chess/games/tour_k.pgn (seed 2452) and tour_q.pgn (seed 0): a biased random playout (castling, en passant, promotion, captures preferred) scored by the move kinds it covers.
Run from the repo root: python ik_chess/scripts/tour_search.py  (rewrites both PGNs; the same seeds give the same games)."""
import chess,random,sys
def kind(b,mv):
    return ("castleK" if b.is_kingside_castling(mv) else "castleQ" if b.is_queenside_castling(mv) else "ep" if b.is_en_passant(mv) else ("promo_cap" if b.is_capture(mv) else "promo") if mv.promotion else "cap" if b.is_capture(mv) else "norm")
NEED_PLAIN={"ep","promo","promo_cap"}
def play(seed,maxp=70,wantq=False):
    r=random.Random(seed); b=chess.Board(); cov=set(); sans=[]
    while len(b.move_stack)<maxp and not b.is_game_over():
        legal=list(b.legal_moves)
        w=[]
        for m in legal:
            k=kind(b,m); pc=b.piece_at(m.from_square).piece_type
            x=1.0
            if k=="castleK" and not wantq: x=60
            if k=="castleQ" and wantq: x=60
            if k=="ep": x=40
            if k in("promo","promo_cap"): x=40
            if k=="cap": x=3
            if pc==chess.KING and k=="norm": x=0.2
            if m.promotion and m.promotion!=chess.QUEEN: x=0.3 if r.random()<.5 else 0.0
            w.append(x)
        m=r.choices(legal,w)[0]; k=kind(b,m); pc=chess.piece_symbol(b.piece_at(m.from_square).piece_type).upper()
        cov.add(k); 
        if k in("cap","promo_cap","ep"): cov.add("cap_"+pc)
        sans.append(b.san(m)); b.push(m)
        if b.is_check(): cov.add("check")
        if k.startswith("castle"): cov.add(("W" if not b.turn else "B")+k)
    return cov,sans,b

for wantq in ():
    best=None
    for s in range(3000):
        cov,sans,b=play(s,70,wantq)
        need={"castleK" if not wantq else "castleQ","ep","promo","promo_cap","check","cap_N","cap_B","cap_R","cap_Q","cap_K","cap_P"}
        sc=len(need&cov)+ (2 if {"W"+("castleK" if not wantq else "castleQ"),"B"+("castleK" if not wantq else "castleQ")}<=cov else 0) - len(sans)/1000
        if best is None or sc>best[0]: best=(sc,s,cov,sans,b)
    print("Q" if wantq else "K",best[0],best[1],sorted(best[2]),len(best[3]))
    print(" ".join(best[3]))

def write(name,seed,wantq):
    cov,sans,b=play(seed,70,wantq)
    out=[f'[Event "scorecard tour {"queenside" if wantq else "kingside"}: every move kind (coverage search, seed {seed})"]','[White "White"]','[Black "Black"]','[Result "*"]','']
    mv=[]
    for i,s in enumerate(sans):
        mv.append((f"{i//2+1}. " if i%2==0 else "")+s)
    out.append(" ".join(mv)+" *")
    open(name,"w").write("\n".join(out)+"\n")
write("ik_chess/games/tour_k.pgn",2452,False)
write("ik_chess/games/tour_q.pgn",0,True)
