"""Small browser tool to confirm/correct the user's set-adaptation pairs (cb-9r03): drag the 4 board corners (off-frame allowed) and type the
pieces on each square, with drafts prefilled. Stdlib server + cv2. Answers are append-only JSONL; the last line per image wins.

  python label_pairs.py --draft docs/setadapt/user_pairs_draft.json --images DIR --answers answers.jsonl [--port 8772]
  -> prints  http://127.0.0.1:PORT/?t=TOKEN   (fresh token every start; every request needs it)

Keys: P N B R Q K = white piece, p n b r q k = black piece, e / 0 / space = empty, x or ? = hidden / cannot tell (not scored),
arrows = move the selected square (board coordinates), Enter = save + next image, [ ] = rotate which corner is a1.
Corner order is a1, h1, h8, a8 (a1 = White's left corner seen from White's side)."""
import argparse, json, os, secrets, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse
import cv2

FILES = {"5": "5.png", "6": "6.png", "7": "7.png", "8": "8.png", "1b": "1b.png", "2": "2.png", "3": "3.png", "4": "4.png"}
ORDER = ["5", "6", "7", "8", "1b", "2", "3", "4"]
NOTES = {
    "5": "SET B START. White = the white-stemmed gold pieces. Black king and queen swapped as photographed (k on d8, q on e8): CONFIRMED. White queen is hidden behind pawns: assumed on d1.",
    "6": "SET B QUERY (game). Corners were WRONG in my draft: please drag the 4 corners onto the playing area (a1 = the corner under the near white rook as seen from White's side). Then type the pieces; press x on squares you cannot see.",
    "7": "SET C START. ASSUMPTION: the lighter metal is White, so silver = White, gold = Black. Back rows are drawn K on d, Q on e for both sides: UNSURE which figure is king and which queen, please check. Flip colours if silver is Black.",
    "8": "SET C QUERY (game). Corners are my guess: drag them (off-frame allowed). a1 = far-left corner here, silver on the left edge. Type what you can see, x for hidden squares.",
    "1b": "SET A START (extra angle). ASSUMPTION: the lighter metal is White, so gold = White, copper = Black. Gold king/queen/bishop squares are UNVERIFIED (drawn Q d1, K e1); copper drawn k d8, q e8. Figures: tower rook, horse knight, armoured knight bishop, dragon pawn, wizard king, lady queen.",
    "2": "SET A QUERY (game). The board runs off the picture: drag the corners to where the real corners are, even outside the image. Then type the pieces, x for hidden squares.",
    "3": "SET D START (Egyptian). ASSUMPTION: lighter metal is White, so gold = White, copper = Black. Gold king/queen squares UNVERIFIED (drawn Q d1, K e1); copper drawn k d8, q e8. Figures: pharaoh king, Nefertiti queen, mitre bishop, Anubis knight, obelisk rook, skull bust pawn.",
    "4": "SET D QUERY (game). The board is cut off at the left and bottom: drag the corners (off-frame allowed) and type the pieces, x for hidden squares.",
}
PAGE = r"""<!doctype html><meta charset=utf-8><title>pair labels</title>
<style>html,body{margin:0;height:100%;background:#222;color:#eee;font:14px sans-serif;overflow:hidden}
#bar{position:fixed;top:0;left:0;right:0;background:#111;border-bottom:2px solid #888;padding:5px 8px;z-index:5}
#bar div{margin:2px 0}button{margin:1px 2px;padding:2px 8px}#note{background:#432;padding:3px 6px}
#wrap{position:absolute;left:0;right:0;bottom:0;overflow:auto;background:#555}canvas{display:block;margin:0 auto;cursor:crosshair}
.ok{color:#8f8}.todo{color:#fb6}.dot{display:inline-block;width:11px;height:11px;border-radius:6px;margin:0 3px 0 10px;vertical-align:middle}</style>
<div id=bar>
<div><b>How:</b> drag the 4 dots onto the board corners (off-frame is fine) &middot; click a square, type <b>P N B R Q K</b> (white), <b>p n b r q k</b> (black), <b>e</b> empty, <b>x</b> hidden &middot; tick both boxes &middot; <b>Enter</b> = save + next</div>
<div>corners in order: <span class=dot style="background:#0f0"></span><b>a1</b> (White's left, from White's side) <span class=dot style="background:#ff0"></span>h1 <span class=dot style="background:#ff0"></span>h8 <span class=dot style="background:#ff0"></span>a8
 &nbsp; <button onclick=rot(-1)>[ rotate a1</button><button onclick=rot(1)>] rotate a1</button>
 <label><input type=checkbox id=cok> <b>corners are right</b></label> <label><input type=checkbox id=lok> <b>pieces are right</b></label>
 <label><input type=checkbox id=names> names</label>
 &nbsp; <button onclick="stash();z*=1.25;load(i)">zoom +</button><button onclick="stash();z/=1.25;load(i)">zoom &minus;</button><button onclick="stash();z=1;load(i)">fit</button>
 <button onclick=save(true)><b>Save + next (Enter)</b></button><button onclick=save(false)>Save</button><button onclick=go(-1)>&lt; prev</button><button onclick=go(1)>next &gt;</button> <span id=msg></span></div>
<div id=top></div><div id=note></div></div>
<div id=wrap><canvas id=c></canvas></div>
<script>
onerror=(m,u,l)=>{document.title='ERR '+m+' @'+l;const e=document.getElementById('msg');if(e)e.textContent='JS ERROR: '+m};
const T=new URLSearchParams(location.search).get('t');
let z=1,items=[],i=0,pts=[],lab=[],sel=0,img=new Image(),s=1,pad=0.2,drag=-1,W=0,H=0;
const c=document.getElementById('c'),g=c.getContext('2d'),wrap=document.getElementById('wrap'),bar=document.getElementById('bar');
const LET='PNBRQK';
async function init(){items=await (await fetch('/api/items?t='+T)).json();load(0)}
function layout(){wrap.style.top=bar.offsetHeight+'px'}
function load(k){i=Math.max(0,Math.min(items.length-1,k));const it=items[i];W=it.w;H=it.h;pts=it.corners.map(p=>[p[0],p[1]]);lab=it.labels.slice();sel=0;
 document.getElementById('cok').checked=!!it.corners_ok;document.getElementById('lok').checked=!!it.labels_ok;
 document.getElementById('note').textContent=it.note;
 document.getElementById('top').innerHTML='<b>images:</b> '+items.map((x,k)=>'<span class="'+(x.corners_ok&&x.labels_ok?'ok':'todo')+'">'+(x.corners_ok&&x.labels_ok?'&#10003;':'&#9675;')+(k==i?' <u>['+x.id+']</u>':' '+x.id)+'</span>').join(' &nbsp; ')+' &nbsp; ('+(i+1)+'/'+items.length+')';
 layout();const cw=wrap.clientWidth,ch=wrap.clientHeight;s=z*Math.min(cw/(W*(1+2*pad)),ch/(H*(1+2*pad)));
 c.width=Math.round(W*(1+2*pad)*s);c.height=Math.round(H*(1+2*pad)*s);
 wrap.scrollLeft=Math.max(0,(c.width-cw)/2);wrap.scrollTop=Math.max(0,(c.height-ch)/2);
 img.onload=draw;const url='/img/'+it.id+'.jpg?t='+T;if(img.dataset.u===url&&img.complete){draw()}else{img.dataset.u=url;img.src=url}}
const X=x=>(x+pad*W)*s,Y=y=>(y+pad*H)*s,IX=x=>x/s-pad*W,IY=y=>y/s-pad*H;
function homog(src,dst){const A=[],b=[];for(let k=0;k<4;k++){const[x,y]=src[k],[u,v]=dst[k];A.push([x,y,1,0,0,0,-u*x,-u*y]);b.push(u);A.push([0,0,0,x,y,1,-v*x,-v*y]);b.push(v)}
 for(let k=0;k<8;k++){let m=k;for(let r=k+1;r<8;r++)if(Math.abs(A[r][k])>Math.abs(A[m][k]))m=r;[A[k],A[m]]=[A[m],A[k]];[b[k],b[m]]=[b[m],b[k]];
  for(let r=0;r<8;r++)if(r!=k){const f=A[r][k]/A[k][k];for(let q=k;q<8;q++)A[r][q]-=f*A[k][q];b[r]-=f*b[k]}}
 const h=b.map((v,k)=>v/A[k][k]);return[[h[0],h[1],h[2]],[h[3],h[4],h[5]],[h[6],h[7],1]]}
function ap(H,x,y){const w=H[2][0]*x+H[2][1]*y+H[2][2];return[(H[0][0]*x+H[0][1]*y+H[0][2])/w,(H[1][0]*x+H[1][1]*y+H[1][2])/w]}
const BS=[[0,0],[8,0],[8,8],[0,8]];
function draw(){g.fillStyle='#666';g.fillRect(0,0,c.width,c.height);g.drawImage(img,X(0),Y(0),W*s,H*s);
 const Hm=homog(BS,pts),P=(u,v)=>{const q=ap(Hm,u,v);return[X(q[0]),Y(q[1])]};
 g.lineWidth=1;g.strokeStyle='rgba(255,255,0,.9)';for(let k=0;k<=8;k++){let a=P(k,0),b=P(k,8);g.beginPath();g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1]);g.stroke();a=P(0,k);b=P(8,k);g.beginPath();g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1]);g.stroke()}
 const sq=sel,f=sq%8,r=Math.floor(sq/8);g.fillStyle='rgba(0,255,255,.3)';g.beginPath();[[f,r],[f+1,r],[f+1,r+1],[f,r+1]].forEach((p,k)=>{const q=P(p[0],p[1]);g[k?'lineTo':'moveTo'](q[0],q[1])});g.fill();
 g.font='bold 22px sans-serif';g.textAlign='center';g.textBaseline='middle';const showN=document.getElementById('names').checked;
 for(let q=0;q<64;q++){const p=P(q%8+.5,Math.floor(q/8)+.5);let t='',col='';const v=lab[q];
  if(v>0){t=LET[(v-1)%6];if(v>6)t=t.toLowerCase();col=v<=6?'#6cf':'#f84'}else if(v<0){t='?';col='#0f0'}else if(showN){t=''}
  if(t){g.lineWidth=4;g.strokeStyle='#000';g.strokeText(t,p[0],p[1]);g.fillStyle=col;g.fillText(t,p[0],p[1])}
  if(showN){g.font='10px sans-serif';g.fillStyle='#fff';g.fillText('abcdefgh'[q%8]+(Math.floor(q/8)+1),p[0],p[1]+15);g.font='bold 22px sans-serif'}}
 const nm=['a1','h1','h8','a8'];pts.forEach((p,k)=>{const x=X(p[0]),y=Y(p[1]);g.fillStyle=k?'#ff0':'#0f0';g.beginPath();g.arc(x,y,8,0,7);g.fill();g.fillStyle='#fff';g.font='bold 14px sans-serif';g.fillText(nm[k],x+16,y-12)})}
c.onmousedown=e=>{const r=c.getBoundingClientRect(),x=e.clientX-r.left,y=e.clientY-r.top;drag=pts.findIndex(p=>Math.hypot(X(p[0])-x,Y(p[1])-y)<16);
 if(drag<0){const Hm=homog(BS,pts),Hi=homog(pts,BS);const q=ap(Hi,IX(x),IY(y));if(q[0]>=0&&q[0]<8&&q[1]>=0&&q[1]<8){sel=Math.floor(q[1])*8+Math.floor(q[0]);draw()}}};
c.onmousemove=e=>{if(drag<0)return;const r=c.getBoundingClientRect();pts[drag]=[IX(e.clientX-r.left),IY(e.clientY-r.top)];document.getElementById('cok').checked=false;draw()};
c.onmouseup=()=>drag=-1;
function rot(d){if(d>0)pts.push(pts.shift());else pts.unshift(pts.pop());document.getElementById('cok').checked=false;draw()}
function setv(v){lab[sel]=v;document.getElementById('lok').checked=false;sel=Math.min(63,sel+1);draw()}
onkeydown=e=>{if(e.target.tagName=='INPUT')return;const k=e.key;
 if(k=='Enter'){save(true);return}
 if(k=='['){rot(-1);return}if(k==']'){rot(1);return}
 if(k=='ArrowRight'){sel=Math.min(63,sel+1)}else if(k=='ArrowLeft'){sel=Math.max(0,sel-1)}else if(k=='ArrowUp'){sel=Math.min(63,sel+8)}else if(k=='ArrowDown'){sel=Math.max(0,sel-8)}
 else if(k=='e'||k=='0'||k==' '){e.preventDefault();setv(0);return}else if(k=='x'||k=='?'){setv(-1);return}
 else if(k.length==1&&'PNBRQK'.includes(k)){setv('PNBRQK'.indexOf(k)+1);return}
 else if(k.length==1&&'pnbrqk'.includes(k)){setv('pnbrqk'.indexOf(k)+7);return}else return;
 e.preventDefault();draw()};
document.getElementById('names').onchange=draw;
async function save(nx){const it=items[i];it.corners=pts.map(p=>[p[0],p[1]]);it.labels=lab.slice();it.corners_ok=document.getElementById('cok').checked;it.labels_ok=document.getElementById('lok').checked;
 const r=await fetch('/api/save?t='+T,{method:'POST',body:JSON.stringify({id:it.id,corners:it.corners,labels:it.labels,corners_ok:it.corners_ok,labels_ok:it.labels_ok})});
 document.getElementById('msg').textContent=r.ok?'saved '+new Date().toLocaleTimeString():'SAVE FAILED '+r.status;if(r.ok&&nx)load(i+1);else if(r.ok)load(i)}
function stash(){const it=items[i];it.corners=pts.map(p=>[p[0],p[1]]);it.labels=lab.slice();it.corners_ok=document.getElementById('cok').checked;it.labels_ok=document.getElementById('lok').checked}
function go(d){stash();load(i+d)}
onresize=()=>{stash();load(i)};
init()
</script>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--draft", required=True)
    ap.add_argument("--images", required=True)
    ap.add_argument("--answers", required=True)
    ap.add_argument("--port", type=int, default=8772)
    ap.add_argument("--token", default=None)
    a = ap.parse_args()
    from gt_overlay import fen_to_labels
    draft = json.load(open(a.draft))
    token = a.token or secrets.token_hex(8)
    lock = threading.Lock()
    state = {}
    for k in ORDER:
        d = draft[k]
        im = cv2.imread(os.path.join(a.images, FILES[k]))
        state[k] = {"id": k, "w": im.shape[1], "h": im.shape[0], "corners": d["corners"], "labels": fen_to_labels(d["fen"]) if d.get("fen") else [-1] * 64,
                    "note": NOTES[k], "corners_ok": False, "labels_ok": False}
    if os.path.exists(a.answers):
        for line in open(a.answers):
            r = json.loads(line)
            state[r["id"]].update({x: r[x] for x in ("corners", "labels", "corners_ok", "labels_ok")})

    class H(BaseHTTPRequestHandler):
        def log_message(self, *x):
            pass

        def _send(self, body, ctype="application/json", code=200):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body if isinstance(body, bytes) else body.encode())

        def _auth(self, u):
            return parse_qs(u.query).get("t", [""])[0] == token

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == "/":
                return self._send(PAGE, "text/html") if self._auth(u) else self._send("bad token", "text/plain", 403)
            if not self._auth(u):
                return self._send("bad token", "text/plain", 403)
            if u.path == "/api/items":
                with lock:
                    return self._send(json.dumps([state[k] for k in ORDER]))
            if u.path.startswith("/img/"):
                k = os.path.basename(u.path)[:-4]
                im = cv2.imread(os.path.join(a.images, FILES[k]))
                s = min(1.0, 1600 / max(im.shape[:2]))
                if s < 1:
                    im = cv2.resize(im, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
                    im = cv2.resize(im, (state[k]["w"], state[k]["h"]))  # keep original pixel coordinates in the page
                return self._send(cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes(), "image/jpeg")
            self._send("not found", "text/plain", 404)

        def do_POST(self):
            u = urlparse(self.path)
            if u.path != "/api/save" or not self._auth(u):
                return self._send("bad", "text/plain", 403)
            d = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            if d["id"] not in state or len(d["labels"]) != 64 or len(d["corners"]) != 4:
                return self._send("bad payload", "text/plain", 400)
            with lock:
                state[d["id"]].update({x: d[x] for x in ("corners", "labels", "corners_ok", "labels_ok")})
                with open(a.answers, "a") as f:
                    f.write(json.dumps(dict(d, ts=time.time())) + "\n")
            self._send("{}")

    srv = ThreadingHTTPServer(("127.0.0.1", a.port), H)
    print(f"http://127.0.0.1:{a.port}/?t={token}", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
