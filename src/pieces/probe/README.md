# Wrist probe and per-square uncertainty (issue #21)

Calibrated per-square uncertainty for the piece classifier, probe planning, and fusion with a second look from the arm's wrist camera
(`wrist_cam.py` in `src/robot/`). Tests: `tests/test_probe.py`. Deck builder: `make_deck.py`.

## Results & presentation

- Deck (committed, 10 slides, overview `00_overview.png`): [results/pieces/probe/feh/](../../../results/pieces/probe/feh/); open it with
  `cd results/pieces/probe/feh && feh --caption-path captions --scale-down --auto-zoom -g 2300x1450 --sort name *.png`.
- Numbers: [RESULTS.md](../../../RESULTS.md), entry "WRIST PROBE (issue #21)".
- Issue [#21](https://github.com/flhkl1/chess-bot/issues/21), PR #25 (merged).
- Related: [camera placement](../camera/README.md) (the overhead camera's view the probe complements), [wrist camera module](../../robot/wrist_cam.py),
  [piece recognition](../../../subprojects/piece-recognition/README.md) (the classifier being calibrated).
- All decks: [docs/PRESENTATIONS.md](../../../docs/PRESENTATIONS.md). Project index: [README](../../../README.md#subprojects).
