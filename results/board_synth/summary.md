args: {'mode': 'synth', 'n': 300, 'seed': 0, 'sq_mm': 35.0, 'max_shift_mm': 100.0, 'max_yaw': 45.0, 'cam_back': 150.0, 'cam_height': 650.0, 'tol_mm': 3.0, 'image': None, 'corners': None, 'save_examples': 12, 'out': '/tmp/be_synth'}

Success = max corner error on the board plane <= 3.0 mm.

| subset | n | fixed-board ok | track-only ok | detect ok | detect err mm (median / p95) | detect err px (median) |
|---|---|---|---|---|---|---|
| all | 300 | 0% | 0% | 96% | 0.43 / 1.75 | 0.34 |
| pieces: empty | 100 | 0% | 1% | 100% | 0.34 / 0.38 | 0.27 |
| pieces: start | 100 | 0% | 0% | 96% | 0.61 / 1.84 | 0.46 |
| pieces: mid | 100 | 0% | 0% | 92% | 0.45 / 70.25 | 0.37 |
| |yaw| 0-10 deg | 67 | 0% | 1% | 93% | 0.43 / 4.42 | 0.34 |
| |yaw| 10-20 deg | 72 | 0% | 0% | 97% | 0.44 / 0.92 | 0.35 |
| |yaw| 20-30 deg | 60 | 0% | 0% | 97% | 0.43 / 1.78 | 0.33 |
| |yaw| 30-45 deg | 101 | 0% | 0% | 97% | 0.41 / 1.55 | 0.33 |
| |yaw| 45-90 deg | 0 | | | | | |
| shift 0-20 mm | 8 | 0% | 12% | 100% | 0.44 / 1.23 | 0.36 |
| shift 20-50 mm | 41 | 0% | 0% | 98% | 0.41 / 0.79 | 0.32 |
| shift 50-100 mm | 186 | 0% | 0% | 96% | 0.43 / 1.70 | 0.36 |
| shift 100-1000000000 mm | 65 | 0% | 0% | 94% | 0.41 / 3.10 | 0.32 |
