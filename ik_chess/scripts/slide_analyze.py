import json,glob,sys,itertools,math
import chess
V,A=0.070,0.4
def t(d_mm):
    d=d_mm/1000.0
    if d<=0: return 0.0
    if d<V*V/A: return 2*math.sqrt(d/A)
    return 2*V/A+(d-V*V/A)/V
def load(f):
    l=[x for x in open(f) if x.startswith('SS ')]; return json.loads(l[0][3:]) if l else None
SQ=[f+r for f in "abcdefgh" for r in "12345678"]
# plausible moves: queen + knight geometry between any two squares
def moves():
    out=set()
    for a in range(64):
        for b in range(64):
            if a==b: continue
            df=abs(chess.square_file(a)-chess.square_file(b)); dr=abs(chess.square_rank(a)-chess.square_rank(b))
            if df==0 or dr==0 or df==dr or (df,dr) in ((1,2),(2,1)): out.add((chess.square_name(a),chess.square_name(b)))
    return out
MV=moves()
def analyse(f,dxmin=None,dxmax=None,st=-170.0,label=''):
    d=load(f)
    if not d: print(label,'no data'); return
    r=d['reach']; lo,hi,step=d['dxs']
    ok={s:[x for x in r[s]['k'] if (dxmin is None or x>=dxmin) and (dxmax is None or x<=dxmax)] for s in SQ}
    stc=min([x for x in set(sum((ok[s] for s in SQ),[]))],key=lambda x:abs(x-st)) if False else st
    unreach=[s for s in SQ if not ok[s]]
    # station nearest to st that exists on grid
    grid=sorted(set(x for s in SQ for x in ok[s]))
    base=st
    need=[s for s in SQ if ok[s] and min(abs(x-base) for x in ok[s])>step/2+1e-9 and base not in ok[s]]
    # slide to reach a square from base
    sl={s:min(abs(x-base) for x in ok[s]) for s in SQ if ok[s]}
    print(f"{label}: step {step:g}, {64-len(unreach)}/64 reachable somewhere (king+pawn, <=15deg){' dx>=%g'%dxmin if dxmin is not None else ''}; unreachable: {unreach}")
    atbase=[s for s in SQ if any(abs(x-base)<step/2 for x in ok[s])]
    print(f"   reachable at the station {base:g}: {len(atbase)}/64; need a slide: {[ (s,round(sl[s])) for s in SQ if s in sl and s not in atbase]}; max slide {max(sl.values()):.0f} mm")
    # moves
    n=0;carry=0;ex=[];tt=[];pre=0
    for (a,b) in MV:
        if not ok[a] or not ok[b]: continue
        n+=1
        # best (A,B): minimise path st->A->B->st
        best=None
        for A_ in ok[a]:
            for B_ in ok[b]:
                if A_!=B_ and 0:
                    pass
        # candidate sets limited to nearest few for speed
        ca=sorted(ok[a],key=lambda x:abs(x-base))[:8]; cb=sorted(ok[b],key=lambda x:abs(x-base))[:8]
        common=[x for x in ok[a] if x in ok[b]]
        if common:
            A_=min(common,key=lambda x:abs(x-base)); cost=2*abs(A_-base); kind='pre'
            tm=2*t(abs(A_-base)) if abs(A_-base)>1e-9 else 0.0
        else:
            bestc=None
            for A_ in ca:
                for B_ in cb:
                    c=abs(A_-base)+abs(B_-A_)+abs(B_-base)
                    if bestc is None or c<bestc[0]: bestc=(c,A_,B_)
            c,A_,B_=bestc; tm=t(abs(A_-base))+t(abs(B_-A_))+t(abs(B_-base)); kind='carry'; carry+=1; ex.append((a,b,A_,B_))
        tt.append(tm)
    tt.sort()
    print(f"   {n} plausible moves (queen/knight geometry): carry-slide needed {carry} ({100*carry/max(n,1):.1f}%); extra carriage time/move: median {tt[len(tt)//2]:.1f} s, 90% {tt[int(.9*len(tt))]:.1f} s, max {tt[-1]:.1f} s (70 mm/s, 0.4 m/s2, empty slides + carry + return)")
    if ex: print('   carry examples:',ex[:6])
    return ok
for f,lab,kw in [('sh_ss_f-7_b4_dy-5.log','FLOOR -7 board4 dy -5 (75 mm playing edge)',{}),('sh_ss_f-7_b4_dy0.log','FLOOR -7 board4 dy 0 (80 mm)',{}),('sh_ss_s30_f-7_b4_dy10.log','FLOOR -7 board4 dy +10 (90 mm)',{}),
                 ('sh_ss_s30_f-55_b4_dy-5.log','FLOOR -55 board4 dy -5',{}),('sh_ss_s30_f-55_b4_dy10.log','FLOOR -55 board4 dy +10',{})]:
    analyse(f,label=lab+' | interior board (no stop)',**kw)
    analyse(f,dxmin=-74,label=lab+' | END spot (dx>=-74)',**kw)
