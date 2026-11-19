# Harvest: labelled real board frames from online video

Pipeline (see RESULTS.md, "HARVEST" entries): `discover.py` / `ytq.py` (find stream videos for lichess broadcasts) -> `probe.py` (5-frame board/elevation check)
-> `run_video.py` (fetch frames, `read_frames.py` on the GPU via dibs, `align.py` Viterbi PGN alignment, `filters.py`, `finalize.py`) -> `build_manifest.py` -> `deck.py`.
`overlay_chain.py` reads an on-screen 2D board into a PGN-free chain of legal positions. Acceptance: >= 62/64 pieces, >= 62/64 occupancy, rotation margin >= 6,
beats every other position by >= 1, stable dwell, <= 6 frames per position and video. Frames are never committed (YouTube pixels, data/harvest/ is gitignored).

## Results & presentation

- Deck (local only, shows YouTube frames): `results/pieces/harvest2/feh/` (overview slide first, per-source examples, elevation histogram, acceptance; captions in `captions/<name>.txt`).
  Show: `feh -F -D 8 results/pieces/harvest2/feh/*.png` (or the repo's deck viewer convention). Regenerate: `python src/pieces/harvest/build_manifest.py && python src/pieces/harvest/deck.py`.
- Label tool (uncertain squares only): `tools/label_ui/run.sh data/harvest/queue2/queue.jsonl data/harvest/queue2/answers.jsonl` (http://localhost:8765, light mode); fold answers back with `python src/pieces/harvest/fold_answers.py <queue> <answers>`. See `tools/label_ui/README.md`.
- Docs: RESULTS.md (HARVEST entries, 2026-11-17 and later), issue flhkl1/chess-bot#27, PRs #29 (first harvest) and #42 (scale-up).
