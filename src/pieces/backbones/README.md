# Foundation backbones (#58, cb-58)

Which pretrained trunk, fine-tuned with ONE recipe (8 boards x K=24 crops, 3 epochs, layer-wise LR decay 0.85), generalises best to unseen chess sets.
Trained on Colab (A100/L4, about 41 units for the seven runs), scored locally under dibs on the same scorers as the shipped ViT-S.

## Results & presentation

Deck: `results/pieces/backbones/feh/` (figures only, committed). Open: `cd results/pieces/backbones/feh && feh --caption-path captions --scale-down --auto-zoom -g 2300x1450 --sort name *.png`. Regenerate: `aggregate.py`, `paired_fenit.py`, then `deck.py`.
Full table: `results/pieces/backbones/table.md` (all columns, one row per trunk).

| trunk | video exact % | Fenit exact % (45-65 deg) | ChessQ-50 exact % | ms/board (4060) |
|---|---|---|---|---|
| DINOv2-S (control, reproduces vits_upright: val 99.40 vs 99.4) | 61.7 | 28 (22) | 10 | 32 |
| DINOv2-B | 71.7 | 32 (31) | 32 | 98 |
| **DINOv2-L** | **79.2** | **42 (47)** | **36** | 311 |
| DINOv3-B | 59.8 | 31 (28) | 24 | 94 |
| SigLIP2-B | 52.9 | 24 (20) | 20 | 73 |
| EVA02-B | 63.3 | 21 (16) | 18 | 147 |
| ConvNeXt-V2-B | 17.8 | 5 (8) | 0 | 195 |

Findings: DINOv2 scales (S < B < L). Paired cluster bootstrap on Fenit (`paired_fenit.json`): L vs B +10.4 boards-exact points (95% CI 6.7 to 16.8), +16.9 at 45-60 deg (10.0 to 24.3); SigLIP2-B and EVA02-B are worse than B; DINOv3-B and B are not distinguishable. ConvNeXt-V2-B fails under this recipe (val 95.9, ChessReD exact 18, first run FAILED): a recipe failure, not a ranking. Kripner king type is 12-30% for all trunks (noise-level, nobody solves the robot-camera king).
Reproduction gate (reference row `multiset_vits_upright` in table.md, same scorers): the DINOv2-S control matches the shipped ViT-S on held-out videos (61.7 vs 62.5 exact) and Fenit (28 vs 27), but is lower on ChessReD exact (84.0 vs 88.6) and ChessQ-50 (10 vs 20, n=50) and differs on Kripner king type (30% vs 6%, noise-level on one set). So the recipe reproduces the ViT-S on videos and Fenit, not on every set; the S-vs-B-vs-L ordering is read within the shared recipe.
Caveats: ChessQ-50 has n=50 (noisy); one seed each; ConvNeXt untuned.

## Retrain on the #59 combined manifests (2026-11-19)
Same recipe, 26,445 training boards. Rows `*_comb` in table.md. Unseen exact (ChessQ-50 / Fenit), %: DINOv2-S 24 / 33 (old data 10 / 28), DINOv2-B 30 / 47 (32 / 32), **DINOv2-L 32 / 55 (36 / 42)**. Paired Fenit exact gain from the new data: L +12.4 points (95% CI 6.7 to 17.2), B +15.7 (11.5 to 22.3); L_comb vs old L at 45-60 deg +9.6 (0 to 22). ChessQ-50 is flat to slightly lower (L -4.0, CI -13.5 to 5.5; n=50, automatic corners). In-domain: videos exact L 81.7, ChessReD exact 98.4. Remaining Fenit errors of L_comb: 709 wrong squares in 299 photos, 226 of them white/black colour swaps (P<->p 226), then knight and rook colour; the photos show brown-wood vs black pieces, so "white" is brown: colour, not type, is now the unseen-set limit.

## Colour ceiling on Fenit (2026-11-19)
`colour_ceiling.py` (results/pieces/backbones/colour_ceiling_dinov2_l_comb.json), DINOv2-L combined, 299 photos, same type/occupancy for every rule. Exact boards %: current rule (2-means on piece embeddings, lighter cluster = White) 54.5; ORACLE choice of which cluster is White per board 54.5 (gain 0.0, CI 0 to 0): the cluster-to-side decision is already right on every board where it can be; start-layout rule 48.2 (-6.4, CI -9.9 to -3.0; Fenit boards are mid-game, so this rule does not apply here); per-square logistic on (embedding, luminance) trained on Fenit itself (optimistic) 53.5 (-1.0, CI -2.9 to 0.5). The 2-means clusters themselves are impure: mean colour purity 0.90, 65 of 299 boards below 0.95. So no board-level side rule can fix the colour swaps; the colour information is missing from the per-square embedding for brown-vs-black sets.
