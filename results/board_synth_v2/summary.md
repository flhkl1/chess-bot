args: {'mode': 'synth', 'n': 150, 'seed': 0, 'sq_mm': 35.0, 'max_shift_mm': 100.0, 'max_yaw': 45.0, 'cam_back': 150.0, 'cam_height': 650.0, 'tol_mm': 3.0, 'image': None, 'corners': None, 'save_examples': 12, 'out': '../../results/board_synth_v2'}

Success = max corner error on the board plane <= 3.0 mm.

| subset | n | fixed-board ok | track-only ok | detect ok | detect err mm (median / p95) | detect err px (median) |
|---|---|---|---|---|---|---|
| all | 150 | 0% | 0% | 95% | 0.44 / 1.65 | 0.36 |
| pieces: empty | 50 | 0% | 0% | 100% | 0.34 / 0.39 | 0.28 |
| pieces: start | 50 | 0% | 0% | 94% | 0.58 / 6.46 | 0.47 |
| pieces: mid | 50 | 0% | 0% | 92% | 0.47 / 4.59 | 0.39 |
| |yaw| 0-10 deg | 31 | 0% | 0% | 87% | 0.44 / 57.89 | 0.35 |
| |yaw| 10-20 deg | 43 | 0% | 0% | 98% | 0.46 / 0.92 | 0.37 |
| |yaw| 20-30 deg | 29 | 0% | 0% | 100% | 0.39 / 1.19 | 0.32 |
| |yaw| 30-45 deg | 47 | 0% | 0% | 96% | 0.45 / 1.63 | 0.38 |
| |yaw| 45-90 deg | 0 | | | | | |
| shift 0-20 mm | 2 | 0% | 0% | 100% | 0.44 / 0.49 | 0.36 |
| shift 20-50 mm | 18 | 0% | 0% | 100% | 0.42 / 0.65 | 0.35 |
| shift 50-100 mm | 101 | 0% | 0% | 95% | 0.44 / 1.75 | 0.38 |
| shift 100-1000000000 mm | 29 | 0% | 0% | 93% | 0.39 / 3.53 | 0.33 |
