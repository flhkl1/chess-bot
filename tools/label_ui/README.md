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


## 2026-11-23 additions
- **Per-queue token.** `/api/queue` items carry `v` = sha1(queue path + mtime + size)[:8]. Every image URL is `/crop|frame/<qid>.jpg?v=<v>` and every answer posts `v`. A request or answer with a missing or wrong `v` gets HTTP 409 (stale page after a restart or a queue switch; the page alerts to reload). Queues reuse qids, so without this a cached crop of another queue could be shown for the same qid.
- **Keys.** Shift+A = accept guess 1 for all unanswered squares of the board (recorded `mode: accept_all`, never counted as human confirmation in eval sets); Shift+G = whole board bad (`mode: bad_board`).
- **Item fields.** `shown` (text under the guesses, e.g. "you: X / model: Y" in review queues), `note`, `group`.
- **All-done screen.** When every item is answered the page shows a summary from `/api/summary` (batch name, squares and boards, time first to last answer and work time, review counts, running totals); arrow keys / u go back.
- **Serving.** `src/pieces/percep_data/serve_queue.sh <dir under data/harvest>`; `wait_complete.sh <next dir>` switches when the served queue is complete. Answers files are append-only and never touched.
- **Test.** `python tools/label_ui/test_stale_cache.py` (5 tests, incl. a headless-chromium render of the done screen).
