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
| `run_service.sh` | starts the board-state service for a game (window SERVICE); margin 1.0 when the side camera is missing |

`board_state.py` is copied here and not merged into a module because main has no `board_state` module under `src/`, only an older
archived snapshot in `night_1208/run_logs/board_state/`.

Launch:

    PIECES=... play_white.sh NAME FEN

Self-play, the arm making White's and Black's moves (someone still stands at the power switch):

    play_white.sh NAME FEN --engine-both

## Capture box spots (added 2026-12-20)

- `tray_slots_B_1219.json`: the 4 box spots the Dec 19 games used. It has no `drop` settings, so the arm sets down at the hover's own heading with the full 18 deg release.
- `tray_slots_B_1220_box5.json`: 5 box spots. Each spot has its own jaw heading (`drop.yaw_deg`) and a narrower release (`drop.release_extra_mm`). In the twin they keep 5.1 mm to the walls and 5.8 mm to earlier pieces, with the wrist camera housing included. Needs the drop patch in `run_real.turn_for_drop` and `play_loop.slot_drop`.
- `tray_slots_B_1220.json`: the same 5 plus 2 spots on the desk past the box's far wall. These are only safe once the lamp cord there is moved about 5 cm away from them.

Launch with `CL_TRAY_SLOTS=<file>`. The ledger resets itself when a game starts with all 32 pieces.

## Evening of 2026-12-20 (game1220a, game1220b)

- **Captures are dropped, not placed.** The user, after game1219a stalled 9 tries on Rxd1 with "no free table slot": "I really dont care about captures. Just drop them from a relatively high height anywhere in the box." With `CL_BOX_DROP=1` (the `play_white.sh` default), `play_loop.table_slot` hands out the box slots in turn with no ledger, so the box never fills, and `run_real.hop` opens the jaw at the carry height over the slot. The piece's base is about 11 cm over the box floor; the walls are 4.5 cm. Twin: 12 captures in a row, 12 by the loop, 0 by hand. Real: game1220b's Nxd1 dropped the queen from 113 mm. `CL_BOX_DROP=0` sets pieces down on a free slot as before.
- **Look shift limit 70 mm.** Before a tall piece (Q, K, B) is grasped, the loop moves the wrist camera straight over it. Over rank 1 that move is 51-52 mm, and the old 50 mm limit in `RealWorld.expect_offset` stopped every try of game1220a's Nxd1 (and game1219a's Bf4 from c1). The limit is now 70 mm; `tests/test_expect_offset.py`.
- **Board reader in lamp light.** In the evening, with the desk lamp beside the board, the overhead frame gave "no lattice" even after the CLAHE 2.0 retry. CLAHE 4.0 on 16x16 tiles finds the board, and the read matched the game's position.
- **Side camera missing.** The side camera (NexiGo) fell off the USB bus on Dec 19 and again on Dec 20, and the game then stopped at its start ("cannot open camera"). When it is missing, `play_white.sh` writes a copy of the config without it (`cam_diagonal: null`), and `run_service.sh` confirms moves at margin 1.0, as on 2026-12-10 when only the overhead read the board.
