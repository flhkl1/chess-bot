# chesscog-style fine-tune arm (cb-nza0): results

Pre-registered in docs/setadapt/design.md (addendum 2026-11-28). Support = ONE start-position photo per set (benchmarks have one; chesscog used two). Queries: fixed subsets (Fenit 100 boards, up to 40 per video). One fit seed. Software: timm 1.0.31 (scratch pip install), base reader train13_B_full. One unreadable Fenit image excluded before the subset draw (design.md amendment). CI = paired bootstrap 95% of (method - base), clustered by board (T1) or set (T2).


## T1 Fenit, exact-start support (1 set)

100 query boards.

| method | squares err % | pieces right % | exact boards % | flips | colour-only | type-only | d pieces right (CI) | d sq err (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|
| base | 4.89 | 78.8 | 39.0 | 2 | 154 | 95 | - | - | - |
| few_fused_290 | 4.98 | 79.1 | 37.0 | 2 | 160 | 95 | +0.29 [-0.21, +0.88] | +0.09 [-0.02, +0.22] | -2.00 [-5.00, +0.00] |
| ft | 14.45 | 41.7 | 0.0 | 0 | 14 | 392 | -37.04 [-42.63, -31.85] | +9.56 [+8.28, +10.95] | -39.00 [-48.00, -29.00] |
| ft+base | 6.69 | 70.0 | 9.0 | 0 | 79 | 147 | -8.74 [-11.82, -5.71] | +1.80 [+1.16, +2.50] | -30.00 [-39.00, -20.00] |
| ft+few | 5.06 | 79.1 | 32.0 | 1 | 137 | 113 | +0.36 [-1.09, +1.80] | +0.17 [-0.12, +0.48] | -7.00 [-13.00, -1.00] |
| ft_noshear | 18.81 | 36.7 | 0.0 | 4 | 39 | 344 | -42.09 [-48.78, -35.86] | +13.92 [+12.37, +15.48] | -39.00 [-48.00, -29.00] |
| ft_WRONGSET | 38.33 | 16.6 | 0.0 | 4 | 51 | 667 | -62.17 [-67.41, -57.14] | +33.44 [+30.53, +36.63] | -39.00 [-48.00, -29.00] |
| ft_SWAPPED_vs_true | 21.47 | 5.3 | 0.0 | 75 | 589 | 46 | -73.50 [-81.02, -66.24] | +16.58 [+14.25, +18.81] | -39.00 [-48.00, -29.00] |
| ft_SWAPPED_vs_swappedtruth | 13.41 | 42.5 | 0.0 | 1 | 73 | 428 | - | - | - |

## T2 test videos, support within 8 squares of start (12 sets)

374 query boards.

| method | squares err % | pieces right % | exact boards % | flips | colour-only | type-only | d pieces right (CI) | d sq err (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|
| base | 0.60 | 98.4 | 71.4 | 0 | 25 | 94 | - | - | - |
| few_fused_290 | 0.61 | 98.5 | 70.6 | 0 | 26 | 89 | +0.10 [+0.00, +0.24] | +0.01 [-0.05, +0.10] | -0.80 [-4.80, +1.78] |
| ft | 35.98 | 23.9 | 0.0 | 0 | 103 | 2798 | -74.54 [-80.35, -68.39] | +35.38 [+31.50, +39.37] | -71.39 [-85.87, -56.29] |
| ft+base | 6.13 | 83.8 | 6.7 | 0 | 33 | 349 | -14.66 [-19.97, -10.05] | +5.53 [+3.71, +7.74] | -64.71 [-77.92, -51.53] |
| ft+few | 0.72 | 98.2 | 65.5 | 0 | 45 | 96 | -0.17 [-0.52, +0.22] | +0.12 [-0.03, +0.26] | -5.88 [-13.22, +1.95] |
| ft_noshear | 31.20 | 27.2 | 0.0 | 0 | 59 | 1903 | -71.18 [-80.37, -62.79] | +30.60 [+25.89, +35.68] | -71.39 [-85.87, -56.29] |
| ft_WRONGSET | 36.63 | 24.3 | 0.0 | 8 | 391 | 2398 | -74.07 [-81.25, -67.60] | +36.03 [+30.41, +43.19] | -71.39 [-85.87, -56.29] |
| ft_SWAPPED_vs_true | 44.40 | 4.7 | 0.0 | 315 | 1648 | 312 | -93.68 [-95.68, -91.59] | +43.80 [+37.44, +49.90] | -71.39 [-85.87, -56.29] |
| ft_SWAPPED_vs_swappedtruth | 39.23 | 19.1 | 0.0 | 0 | 409 | 2360 | - | - | - |
