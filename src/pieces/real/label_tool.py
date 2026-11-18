# ruff: noqa: SIM115
"""Browser tool to label the user's multi-angle test photos (corners; one FEN per position).

  python src/pieces/real/label_tool.py --photos data/pieces/user_photos --out data/pieces/user_photos/labels.json \
      [--board results/pieces/real/base/board/board.pt]
then open http://127.0.0.1:8765 . Photo names follow the capture protocol: P<position>_e<elev>_d<dir>.jpg (P0 = overhead has no
_d). For each photo BoardNet (if --board is given and loads) suggests the 4 corners; drag them onto the 4 outer corners of the 8x8
playing area. The label 'a1' must sit on the corner of square a1 (White's left, bottom-left from White's side); the order is
a1, h1, h8, a8 - press 'R' to rotate the labels over the 4 points instead of dragging all of them. Enter / the Save button
confirms and moves on; saved to --out (JSON: file -> corners in original pixels, position, fen, nominal elevation/direction).
Not validated with real user photos yet (none exist at the time of writing).
"""

import argparse
import json
import os
import re
import sys
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..")]
FENS = {  # positions of the protocol (verified with python-chess; see README)
    "P1": "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR",
    "P2": "r1bqk2r/1pppbppp/p1n2n2/4p3/B3P3/5N2/PPPP1PPP/RNBQ1RK1",
    "P3": "rn2k2r/pp3ppp/2p1pn2/q7/1b1P4/2N2Q1P/PPPB1PP1/2KR1B1R",
}
PAGE = """<!doctype html><meta charset=utf-8><title>corner labels</title>
<style>body{font:14px sans-serif;margin:8px}canvas{border:1px solid #888;cursor:crosshair}</style>
<div id=info></div><canvas id=c></canvas><br>
<button onclick=rot()>R: rotate a1 label</button> <button onclick=save()>Enter: save + next</button> <button onclick=skip()>skip</button>
<script>
let files=[],i=0,pts=[],img=new Image(),sc=1,drag=-1,labels=['a1','h1','h8','a8'];
const c=document.getElementById('c'),g=c.getContext('2d');
async function init(){files=await (await fetch('/list')).json();next(0)}
async function next(d){i+=d;if(i>=files.length){document.body.innerHTML='<h3>all done</h3>';return}
 const r=await (await fetch('/sugg?f='+encodeURIComponent(files[i]))).json();sc=r.scale;pts=r.corners.map(p=>[p[0]*sc,p[1]*sc]);
 img.onload=()=>{c.width=img.width;c.height=img.height;draw()};img.src='/img?f='+encodeURIComponent(files[i]);
 document.getElementById('info').textContent=files[i]+'  ('+(i+1)+'/'+files.length+')  fen '+r.fen+(r.done?'  [already saved]':'')}
function draw(){g.drawImage(img,0,0);g.lineWidth=2;g.strokeStyle='red';g.beginPath();pts.forEach((p,k)=>g[k?'lineTo':'moveTo'](p[0],p[1]));g.closePath();g.stroke();
 pts.forEach((p,k)=>{g.fillStyle=k?'yellow':'lime';g.beginPath();g.arc(p[0],p[1],7,0,7);g.fill();g.fillStyle='white';g.fillText(labels[k],p[0]+9,p[1]-9)})}
c.onmousedown=e=>{const r=c.getBoundingClientRect(),x=e.clientX-r.left,y=e.clientY-r.top;drag=pts.findIndex(p=>Math.hypot(p[0]-x,p[1]-y)<14)};
c.onmousemove=e=>{if(drag<0)return;const r=c.getBoundingClientRect();pts[drag]=[e.clientX-r.left,e.clientY-r.top];draw()};
c.onmouseup=()=>drag=-1;
function rot(){labels.push(labels.shift());draw()}
async function save(){const a=labels.indexOf('a1');const o=[0,1,2,3].map(k=>pts[(a+k)%4]);
 await fetch('/save',{method:'POST',body:JSON.stringify({f:files[i],corners:o.map(p=>[p[0]/sc,p[1]/sc]),order:labels.join(',')})});next(1)}
function skip(){next(1)}
onkeydown=e=>{if(e.key=='Enter')save();if(e.key=='r'||e.key=='R')rot()}
init()
</script>"""


def suggest(path, model):
    img = cv2.imread(path)
    if model is None:
        h, w = img.shape[:2]
        return np.array([[0.2 * w, 0.8 * h], [0.8 * w, 0.8 * h], [0.8 * w, 0.2 * h], [0.2 * w, 0.2 * h]])
    from infer import board_probs, fit_board, letterbox, to_input

    lb, A = letterbox(img)
    d = fit_board(board_probs(model, to_input(lb)[None])[0], A)
    return d["corners"] if d["ok"] else suggest(path, None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--photos", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--board", default=None)
    ap.add_argument("--port", type=int, default=8765)
    a = ap.parse_args()
    files = sorted(f for f in os.listdir(a.photos) if re.match(r"P[123]_.*\.(jpg|jpeg|png)$", f, re.I))
    labels = json.load(open(a.out)) if os.path.exists(a.out) else {}
    model = None
    if a.board:
        import torch
        from models import BoardNet

        model = BoardNet().cuda().eval()
        model.load_state_dict(torch.load(a.board))
    lock = threading.Lock()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *x):
            pass

        def _send(self, body, ctype="application/json"):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.end_headers()
            self.wfile.write(body if isinstance(body, bytes) else body.encode())

        def do_GET(self):
            u = urlparse(self.path)
            q = parse_qs(u.query)
            if u.path == "/":
                self._send(PAGE, "text/html")
            elif u.path == "/list":
                self._send(json.dumps(files))
            elif u.path == "/img":
                im = cv2.imread(os.path.join(a.photos, os.path.basename(q["f"][0])))
                s = min(1.0, 1100 / max(im.shape[:2]))
                self._send(cv2.imencode(".jpg", cv2.resize(im, None, fx=s, fy=s))[1].tobytes(), "image/jpeg")
            elif u.path == "/sugg":
                f = os.path.basename(q["f"][0])
                im = cv2.imread(os.path.join(a.photos, f))
                s = min(1.0, 1100 / max(im.shape[:2]))
                c = labels[f]["corners"] if f in labels else suggest(os.path.join(a.photos, f), model).tolist()
                self._send(json.dumps({"corners": c, "scale": s, "fen": FENS[f[:2]], "done": f in labels}))

        def do_POST(self):
            d = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            f = os.path.basename(d["f"])
            m = re.match(r"(P\d)_e(\d+)(?:_d(\d))?", f)
            with lock:
                labels[f] = {"corners": d["corners"], "position": m.group(1), "fen": FENS[m.group(1)], "elev_nominal": int(m.group(2)),
                             "dir": None if m.group(3) is None else int(m.group(3)), "corner_order": "a1,h1,h8,a8"}
                json.dump(labels, open(a.out, "w"), indent=1)
            self._send("{}")

    print(f"{len(files)} photos; open http://127.0.0.1:{a.port}")
    HTTPServer(("127.0.0.1", a.port), H).serve_forever()


if __name__ == "__main__":
    main()
