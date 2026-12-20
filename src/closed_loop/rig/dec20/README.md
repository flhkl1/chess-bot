# Dec 19-20 rig launch files

These are the launchers the Dec 19-20 closed-loop games ran with, kept as dated copies (the live copies sit in the rig laptop's
scratch folder). Paths inside them point at that laptop (`~/.cache/claude-scratch/main/rig`, `~/Desktop/chess/...`), so they are a
record of what ran, not files to run from a fresh checkout.

| file | what it is |
| --- | --- |
| `play_white.sh` | one command for a game with the arm as White: servo preflight, board check, helpers, the game |
| `run_game_white.sh` | starts `play_loop.py` for that game (Stockfish 1500 as White through the arm) |
| `tray_slots_B_1219.json` | table slots fitted to the capture box beside the a-file in the new room (`CL_TRAY_SLOTS`) |
| `pieces_kinglow_knight6.json` | piece table rows: king grasped lower, knight jaw close -6 (`--pieces`) |
| `ik_real_long.game.g32.topp3.homeR.json` | the arm config with the right-side rest pose (`CL_CFG`) |
| `board_state.py` | the board-state reader as it ran: CLAHE fallback and `CL_SIDE_WEIGHT` (the overhead and side weighting) |

`board_state.py` is copied here and not merged into a module because main has no `board_state` module under `src/`, only an older
archived snapshot in `night_1208/run_logs/board_state/`.

Launch:

    PIECES=... play_white.sh NAME FEN
