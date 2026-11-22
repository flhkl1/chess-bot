# Drive layout of the data-scale images

Images that are too big for git live on Google Drive, remote `Pathfinder:` (rclone), root `Pathfinder:chess_data/`.
A manifest row with `"store": "drive"` has `path` relative to that root, e.g. `images/chessred_full/train/G001/G001_IMG000.jpg`
-> `Pathfinder:chess_data/images/chessred_full/train/G001/G001_IMG000.jpg`. Rows without `store` (or `"store": "repo"`) are in this repo under `dataset/`.

```
chess_data/images/<name>/<split>/<group>/<id>.jpg      group = video id (YouTube sets) or game id (ChessReD)
  chessred_full/        ChessReD photos NOT in ChessReD2K, 1024 px copies (CC BY-NC-SA 4.0; 8,513 accepted of 8,722)
  yunker_val/           YunkerChess validation split, official frames + extra moments (frame_kind official/extra)
  yunker_r2extra/, chessflow_r2extra/, chessflow_val_r2extra/   frames accepted by labelling round 2 but absent from dataset/ (same videos/splits)
  chessflow_train2/, yunker_test2/   the previously unfetched ChessFlow train / Yunker test videos
  robertramirez/, qatar2023/, totalchess/, ...     harvest-scale (lichess broadcast) frames; qatar2023 has its overlay strip blacked out
```
Manifests: `dataset/manifests/ds_<name>.jsonl` (same row format as `dataset/README.md` plus `store`, `frame_kind`, `pos_id`, `az`, `agree`);
`dataset/manifests/combined_{train,val,test}.jsonl` = everything usable for training, Fenit/ChessQ/Kripner always excluded.
Fetch a set: `rclone copy Pathfinder:chess_data/images/chessred_full ./images/chessred_full --transfers 8`.
The pixels of YouTube-derived sets belong to the channels (research use only); the repo and Drive folder must stay private.
