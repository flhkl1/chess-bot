"""Roboflow Universe search via api.roboflow.com/universe/search (key read at runtime from ~/.config/chess-bot-keys/roboflow_api_key, never printed).
Usage: rf_search.py <out.json>. Many narrow queries x pages; keeps every distinct project with its metadata."""
import json, os, sys, time, urllib.parse, urllib.request
KEY = open(os.path.expanduser('~/.config/chess-bot-keys/roboflow_api_key')).read().strip()
QS = ['chess pieces', 'chess', 'chessboard', 'chess board detection', 'chess piece detection', 'chess positions', 'chess pieces real photos', 'chess dataset', 'chess recognition', 'chess fen', 'chess game', 'chess robot',
      'chess pieces classification', 'chess board corners', 'chess pieces yolo', 'chess pieces object detection', 'chess figures', 'chess set', 'chess tournament', 'over the board chess', 'chess pieces top view', 'chess low light',
      'ajedrez', 'schach', 'echecs', 'xadrez', 'chess pawn knight bishop rook queen king', 'white king black king', 'chess squares', 'chess vision']
out = {}
for q in QS:
    for page in range(1, 8):
        u = 'https://api.roboflow.com/universe/search?' + urllib.parse.urlencode(dict(q=q, page=page, api_key=KEY))
        try: d = json.load(urllib.request.urlopen(urllib.request.Request(u, headers={'User-Agent': 'cs180-research'}), timeout=40))
        except Exception as e: break
        rs = d.get('results') or []
        for r in rs: out.setdefault(r['url'], r)
        if len(rs) < d.get('page_size', 12): break
        time.sleep(0.5)
    print(q, len(out), flush=True)
json.dump(out, open(sys.argv[1], 'w'))
