"""Kaggle dataset search through the REST API (Bearer token read at runtime from ~/.config/chess-bot-keys/kaggle_api_token, never printed).
Usage: kaggle_search.py <out.json>."""
import json, os, sys, time, urllib.parse, urllib.request
K = open(os.path.expanduser('~/.config/chess-bot-keys/kaggle_api_token')).read().strip()
QS = ['chess pieces', 'chess', 'chessboard', 'chess board images', 'chess piece detection', 'chess pieces images', 'chess positions photos', 'chess recognition', 'chess fen images', 'chess piece classification',
      'chess dataset images', 'chess pieces real', 'chess pieces yolo', 'chess board corners', 'over the board chess', 'chess game photos', 'chess vision', 'chess robot', 'chess pieces annotated', 'ajedrez']
out = {}
for q in QS:
    for page in range(1, 6):
        u = 'https://www.kaggle.com/api/v1/datasets/list?' + urllib.parse.urlencode(dict(search=q, page=page, sortBy='votes'))
        try: d = json.load(urllib.request.urlopen(urllib.request.Request(u, headers={'Authorization': 'Bearer ' + K, 'User-Agent': 'cs180-research'}), timeout=40))
        except Exception: break
        if not d: break
        for r in d: out.setdefault(r.get('refNullable') or r.get('urlNullable'), r)
        time.sleep(0.5)
    print(q, len(out), flush=True)
json.dump(out, open(sys.argv[1], 'w'))
