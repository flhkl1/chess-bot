args: {'root': '../../data/chessred', 'out': '../../results/board_chessred2k', 'side': 1280, 'n': 600, 'workers': 7, 'tol_sq': 0.1}

Success = max corner error <= 0.1 squares on the board plane, grid not 90 deg off. px = full-res (3072).

| subset | n | success | max-corner err px median | p90 | max-corner err squares median | square-centre err squares median | detector says ok |
|---|---|---|---|---|---|---|---|
| all | 600 | 65.3% | 11.0 | 2239.3 | 0.075 | 0.033 | 75.5% |
| pieces 0-7 | 14 | 64.3% | 9.8 | 991.2 | 0.074 | 0.040 | 85.7% |
| pieces 8-19 | 276 | 68.5% | 10.7 | 2182.9 | 0.076 | 0.034 | 78.3% |
| pieces 20-32 | 310 | 62.6% | 11.5 | 2570.5 | 0.075 | 0.031 | 72.6% |
| detector says ok | 453 | 86.5% | 9.4 | 16.9 | 0.066 | 0.027 | 100.0% |
| detector says not ok | 147 | 0.0% | 1895.5 | 12255.2 | 10.790 | 5.003 | 0.0% |

no board found: 0/600; grid 90 deg off: 90/600; median time 22.64 s/image
