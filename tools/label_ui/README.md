# label_ui

Fast local labelling UI for uncertain squares. Stdlib server + cv2, no internet.

    tools/label_ui/run.sh [queue.jsonl] [answers.jsonl]   # -> http://localhost:8765
    tools/label_ui/run.sh ... ; open  http://localhost:8765/?all=1   # review mode
    python tools/label_ui/make_demo_queue.py   # writes data/harvest/queue_demo/queue.jsonl
    python tools/label_ui/export.py queue.jsonl answers.jsonl out.jsonl

Defaults: `data/harvest/queue/queue.jsonl`, `data/harvest/queue/answers.jsonl`.
Queue line: `{qid,image,corners(a1,h1,h8,a8),sq(0=a1,1=b1,8=a2),guesses[[cls,p]x3],labels(64|null),note,group}`.
Answers are append-only JSONL `{qid,answer(0..12|"cant"|"bad"|null=undo),ts}`; last per qid wins.
Classes: 0 empty, 1-6 PNBRQK white, 7-12 pnbrqk black. White is at the bottom of the zoomed crop.

Keys: `e`/`0`/space = empty; uppercase `P N B R Q K` = white; lowercase `p n b r q k` = black;
`1`/`2`/`3` = accept guess; `x` = can't tell; `g` = bad grid/frame; `u`/Backspace = undo;
arrows = back/forward. Endpoints: `/stats`, `/api/queue`, `/crop/<qid>.jpg`, `/frame/<qid>.jpg`.
`export.py` writes `{frame,sq,label}` for numeric answers and prints bad frames.

## Results & presentation

The tool is used by the harvest (src/pieces/harvest/README.md, "Results & presentation"): launch `tools/label_ui/run.sh <queue.jsonl> <answers.jsonl>` (default queue `data/harvest/queue/`, scale-up queue `data/harvest/queue2/`), open http://localhost:8765. Results: RESULTS.md HARVEST entries, issue #27, PRs #29 and #42. Deck: `results/pieces/harvest2/feh/` (local only).
