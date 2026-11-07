args: {'mode': 'fake', 'n': 30, 'seed': 0, 'sq_mm': 40.0, 'max_shift_mm': 120.0, 'max_yaw': 30.0, 'cam_back': 150.0, 'cam_height': 650.0, 'tol_mm': 3.0, 'image': '../../results/kripner_inspect/fake_base.png', 'corners': '668.62,335.31;400.50,332.18;338.30,648.83;668.77,646.14', 'save_examples': 4, 'out': '../../results/board_kripner_fake_s0'}

Success = max corner error on the board plane <= 3.0 mm.

| subset | n | fixed-board ok | track-only ok | detect ok | detect err mm (median / p95) | detect err px (median) |
|---|---|---|---|---|---|---|
| all | 30 | 0% | 0% | 77% | 0.31 / 370.54 | 0.32 |
| pieces: empty | 0 | | | | | |
| pieces: start | 0 | | | | | |
| pieces: mid | 0 | | | | | |
| |yaw| 0-10 deg | 13 | 0% | 0% | 69% | 0.31 / 327.15 | 0.38 |
| |yaw| 10-20 deg | 7 | 0% | 0% | 100% | 0.25 / 0.34 | 0.28 |
| |yaw| 20-30 deg | 10 | 0% | 0% | 70% | 0.25 / 441.44 | 0.26 |
| |yaw| 30-45 deg | 0 | | | | | |
| |yaw| 45-90 deg | 0 | | | | | |
| shift 0-20 mm | 0 | | | | | |
| shift 20-50 mm | 3 | 0% | 0% | 67% | 0.25 / 130.49 | 0.28 |
| shift 50-100 mm | 11 | 0% | 0% | 82% | 0.30 / 259.89 | 0.31 |
| shift 100-1000000000 mm | 16 | 0% | 0% | 75% | 0.32 / 422.63 | 0.34 |
