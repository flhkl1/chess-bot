# Data card: real labelled board photos (work in progress, percep-data branch)

## Diversity metric (fixed 2026-11-22, so the 10x target cannot drift)
Rows are NOT the unit: video frames of one game are near-duplicates. The unit is the **look cluster** = one physical set + board + light/camera look.
Estimated by `src/pieces/percep_data/{pick_per_group,embed_groups,cluster_sets}.py`: one frame per (split, source, group), DINOv2-small CLS,
centred, average linkage, cosine distance < 0.65. Checked by eye on a cluster sheet (many wood-board Staunton clusters are still near-duplicates, so 71 is an upper-ish count).
Also reported: lighting bins (luminance/colour-cast of that frame: dim L<85, bright, warm/coloured, normal) and angle bins (`elev` or a foreshortening proxy from the corner quad).
**10x target = 10x look clusters AND 10x rows of non-normal light, measured the same way, plus a held-out unseen-set bad-light test.**

## Baseline (combined_{train,val,test}, 2026-11-22), see `dataset/baseline_inventory_20261122.json`
| | rows | groups (videos/games) | look clusters |
|---|---|---|---|
| train | 26,445 | 629 | 67 |
| val | 7,703 (4,738 are Yunker val whose images are NOT on Drive) | 84 | 9 |
| test | 4,071 | 74 | 26 |
| all | 38,219 | 787 | 71 |

Lighting (rows): train normal 25,151 / warm 1,245 / dim 49. Test normal 3,363 / warm 643 / bright 42 / dim 23. Essentially no dim, backlit, single-lamp data.
ChessReD: 100 games = 1 look cluster. Angle (proxy): almost nothing at >= 60 deg or close-up.

## Change 2026-11-22: imageless rows dropped from combined_val
The 4,738 `images/yunker_val/*` rows had no image anywhere (not on Drive, not locally). They were removed from `combined_val.jsonl` (now 2,965 rows, 9 look clusters).
The removed rows are kept in `dataset/manifests/combined_val_yunker_val_imageless.jsonl` in case the videos are re-fetched.
