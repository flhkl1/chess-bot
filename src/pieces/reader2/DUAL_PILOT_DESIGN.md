# Dual architecture pilot: colour-blind TYPE model + board-level COLOUR step (design, written BEFORE any run; percep-model, 2026-11-24)

**Question (user):** can the reader separate light/dark identification from piece type? Today's heads already decide colour at board level (2-means on embeddings, v1c, v2), but the type head itself was never made colour-blind: its features still carry the colour of the training sets.

## 1. TYPE model (7 classes: empty, P, N, B, R, Q, K)
- Same trunk, crops and recipe as the 13-class local control (DINOv2-B, upright per-square crop, 8 boards x 24 squares per step, layer-wise LR decay 0.85, bf16, 3 epochs, same seed); only the label space (7, colour merged) and an extra training-only augmentation differ.
- **Independent per-crop colour randomisation** on the GPU crops (each crop gets its own draw; nothing is shared within a board): hue rotation in YIQ (uniform 0-360 deg), light<->dark inversion of the luminance channel (p = 0.3), greyscale (p = 0.25), chroma scale (0.3-2.0), brightness/contrast jitter. On top of the existing photometric augmentation of the real photo (user-approved). Inference: none.
- Control for the comparison: the 13-class local B (12,109 repo-local training boards, photometric aug ON; held-out numbers already measured: Fenit exact 34.4%, human-45 held-out 4/28, ChessQ-30 23.3%) and the same model's type errors with colour merged.

## 2. COLOUR step (board level, sees all pieces; no network colour)
- Inputs per occupied square: the TYPE model's types, the piece's robust Lab colour (colour_v1.descriptors), the square. Decision = colour v2 (set transformer; the final checkpoint and the early snapshot are both tried) behind explicit **undecided -> probe** (never a confident guess). For scoring only, an undecided piece takes WHITE iff its L* is above the board's mean dark-square L* (a stated fallback, reported as a separate 'undecided' count).
- No colour-count, king-count or legality prior (the kings are not used as anchors).

## 3. Selection and held-out (the v2 lesson: video-frame validation picked a worse model)
- Selection (epoch, colour-step variant) ONLY on a SET-LEVEL set of real boards: the human-45 FIT half (17 boards, 16 distinct looks), by exact boards then side flips; never on video frames, Fenit, ChessQ, Kripner or the human-45 held-out half. The fit half is tiny and noisy: stated, not hidden.
- Final numbers once, on: human-45 held-out (28 boards), Fenit (299), ChessQ-30, Yunker/ChessFlow test frames, Kripner, with board counts and paired comparisons against the control.

## 4. Pre-registered decision rule
Adopt (propose as an option, not the default) only if, versus the control: (a) type errors (colour ignored) are not worse on human-45 held-out and Fenit; (b) side flips on Fenit's flipped boards fall; (c) no source loses more than 2 points of exact boards; (d) the undecided fraction is reported. Otherwise: keep off, report why.

## 5. Pilot and cost
- Pilot: the same 12,109 local boards, 3 epochs, local GPU through dibs (the control took 1 h 54 m at 147 crops/s, 4 GB RAM / 4 GB VRAM). Measure s/step, VRAM, wall time; then estimate (not run) the full 26,445-board run: local about 3.8 h (as the old local B run), Colab A100 about 0.5 h for B. No Colab run before main and the user agree.
