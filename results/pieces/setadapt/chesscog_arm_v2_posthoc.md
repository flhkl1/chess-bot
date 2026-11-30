# chesscog-style fine-tune arm (cb-nza0): results

Pre-registered in docs/setadapt/design.md (addendum 2026-11-28). Support = ONE start-position photo per set (benchmarks have one; chesscog used two). Queries: fixed subsets (Fenit 100 boards, up to 40 per video). One fit seed. Software: timm 1.0.31 (scratch pip install), base reader train13_B_full. One unreadable Fenit image excluded before the subset draw (design.md amendment). CI = paired bootstrap 95% of (method - base), clustered by board (T1) or set (T2).


## T1 Fenit, exact-start support (1 set)

100 query boards.

| method | squares err % | pieces right % | exact boards % | flips | colour-only | type-only | d pieces right (CI) | d sq err (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|
| base | 4.89 | 78.8 | 39.0 | 2 | 154 | 95 | - | - | - |
| few_fused_290 | 4.98 | 79.1 | 37.0 | 2 | 160 | 95 | +0.29 [-0.21, +0.88] | +0.09 [-0.02, +0.22] | -2.00 [-5.00, +0.00] |
| ft | 19.22 | 12.3 | 0.0 | 0 | 0 | 113 | -66.50 [-72.70, -60.11] | +14.33 [+12.30, +16.38] | -39.00 [-48.00, -29.00] |
| ft+base | 9.56 | 56.0 | 1.0 | 0 | 52 | 65 | -22.74 [-26.01, -19.57] | +4.67 [+3.92, +5.50] | -38.00 [-47.00, -28.00] |
| ft+few | 5.36 | 77.3 | 24.0 | 1 | 149 | 129 | -1.44 [-2.91, -0.07] | +0.47 [+0.19, +0.75] | -15.00 [-23.00, -7.00] |
| ft_noshear | 14.36 | 55.8 | 0.0 | 2 | 117 | 407 | -22.96 [-26.99, -19.31] | +9.47 [+7.97, +11.13] | -39.00 [-48.00, -29.00] |
| ft_WRONGSET | 28.69 | 9.5 | 0.0 | 12 | 98 | 296 | -69.31 [-75.11, -63.71] | +23.80 [+21.62, +26.19] | -39.00 [-48.00, -29.00] |
| ft_SWAPPED_vs_true | 25.56 | 0.4 | 0.0 | 6 | 11 | 31 | -78.34 [-84.29, -72.67] | +20.67 [+17.73, +23.59] | -39.00 [-48.00, -29.00] |
| ft_SWAPPED_vs_swappedtruth | 25.48 | 0.8 | 0.0 | 3 | 6 | 72 | - | - | - |

## T2 test videos, support within 8 squares of start (12 sets)

374 query boards.

| method | squares err % | pieces right % | exact boards % | flips | colour-only | type-only | d pieces right (CI) | d sq err (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|
| base | 0.60 | 98.4 | 71.4 | 0 | 25 | 94 | - | - | - |
| few_fused_290 | 0.61 | 98.5 | 70.6 | 0 | 26 | 89 | +0.10 [+0.00, +0.24] | +0.01 [-0.05, +0.10] | -0.80 [-4.80, +1.78] |
| ft | 17.66 | 64.4 | 0.0 | 0 | 117 | 1668 | -34.04 [-40.20, -28.08] | +17.05 [+14.61, +20.00] | -71.39 [-85.87, -56.29] |
| ft+base | 2.74 | 92.9 | 27.3 | 0 | 38 | 255 | -5.56 [-8.32, -3.08] | +2.14 [+1.22, +3.06] | -44.12 [-55.39, -31.93] |
| ft+few | 0.63 | 98.5 | 69.8 | 0 | 34 | 86 | +0.10 [-0.29, +0.57] | +0.03 [-0.14, +0.20] | -1.60 [-8.96, +5.72] |
| ft_noshear | 20.09 | 60.3 | 0.3 | 0 | 63 | 1938 | -38.15 [-50.00, -29.13] | +19.49 [+14.91, +25.17] | -71.12 [-85.52, -55.84] |
| ft_WRONGSET | 31.69 | 39.9 | 0.0 | 1 | 750 | 2013 | -58.47 [-69.15, -47.74] | +31.09 [+23.56, +39.36] | -71.39 [-85.87, -56.29] |
| ft_SWAPPED_vs_true | 39.82 | 1.8 | 0.0 | 372 | 5727 | 41 | -96.61 [-98.22, -94.94] | +39.22 [+35.58, +42.66] | -71.39 [-85.87, -56.29] |
| ft_SWAPPED_vs_swappedtruth | 16.54 | 66.4 | 0.0 | 0 | 156 | 1750 | - | - | - |
