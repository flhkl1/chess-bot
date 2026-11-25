# Set adaptation results (cb-9r03)

This file: v1 in-context model (board-context transformer), then the verdict and the position-prior audit. The same tables for in-context v2 (colour swaps + support dropout) and v3 (per-square, no board context) are in `report_v2.md` and `report_v3.md`; the non-ICL methods are identical in all three.


Numbers are on boards NOT used for any choice. `alone` = the method only; `fused` = log-linear with the base reader (weight fixed on the tune videos). CI = paired cluster bootstrap 95% of (method - base).


## T1 Fenit, exact-start support (1 set, 298 boards)
298 (support, query) pairs, 1 set(s), mean coverage of query pieces by the support classes 100%

| method | squares % | pieces right % | exact boards % | flips | type-only | colour-only | read-empty | empty-read-piece | ECE | d pieces (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 95.7 | 81.0 | 41.9 | 8 | 269 | 387 | 17 | 45 | 0.033 | - | - |
| ncc_alone | 53.9 | 17.8 | 0.0 | 36 | 764 | 275 | 1844 | 5462 | 0.317 | -63.2 [-66.6, -59.5] | -41.9 [-47.7, -35.9] |
| ncc_fused | 95.8 | 80.9 | 41.9 | 10 | 262 | 387 | 32 | 36 | 0.033 | -0.1 [-0.4, +0.2] | -0.1 [-2.3, +2.0] |
| dino_alone | 67.3 | 18.9 | 0.0 | 23 | 689 | 187 | 2104 | 2951 | 0.059 | -62.2 [-65.0, -59.4] | -41.9 [-47.7, -36.6] |
| dino_fused | 95.7 | 80.7 | 40.9 | 9 | 278 | 386 | 22 | 36 | 0.034 | -0.3 [-0.5, -0.1] | -1.0 [-2.7, +0.3] |
| one_alone | 94.6 | 77.5 | 16.8 | 9 | 403 | 408 | 0 | 119 | 0.045 | -3.6 [-4.4, -2.9] | -25.2 [-30.5, -19.5] |
| one_fused | 95.7 | 81.1 | 40.6 | 9 | 271 | 393 | 4 | 66 | 0.037 | +0.1 [-0.2, +0.4] | -1.3 [-3.0, +0.0] |
| few_alone | 95.0 | 79.2 | 27.5 | 9 | 343 | 397 | 1 | 109 | 0.043 | -1.8 [-2.4, -1.2] | -14.5 [-19.1, -10.4] |
| few_fused | 95.6 | 81.1 | 39.6 | 9 | 272 | 393 | 4 | 67 | 0.037 | +0.1 [-0.1, +0.4] | -2.4 [-4.4, -0.7] |
| ttt_alone | 95.2 | 78.5 | 25.8 | 8 | 367 | 367 | 19 | 39 | 0.036 | -2.6 [-3.2, -1.9] | -16.1 [-20.8, -11.4] |
| ttt_fused | 95.6 | 80.2 | 36.6 | 9 | 299 | 381 | 19 | 38 | 0.040 | -0.9 [-1.3, -0.5] | -5.4 [-8.1, -2.7] |
| icl_alone | 96.2 | 82.3 | 55.0 | 11 | 219 | 376 | 35 | 12 | 0.015 | +1.2 [+0.7, +1.9] | +13.2 [+9.1, +17.4] |
| icl_fused | 96.1 | 82.0 | 52.0 | 10 | 230 | 375 | 31 | 18 | 0.038 | +1.0 [+0.4, +1.5] | +9.9 [+6.0, +14.1] |
| few_fused_WRONGSET | 95.6 | 81.1 | 39.3 | 9 | 268 | 395 | 6 | 66 | 0.037 | +0.1 [-0.3, +0.4] | -2.6 [-5.0, -0.3] |
| icl_alone_WRONGSET | 96.2 | 82.3 | 55.7 | 11 | 217 | 377 | 31 | 12 | 0.015 | +1.3 [+0.7, +1.9] | +13.8 [+9.4, +18.5] |
| icl_fused_WRONGSET | 96.1 | 82.1 | 52.7 | 10 | 226 | 377 | 28 | 18 | 0.037 | +1.1 [+0.5, +1.6] | +10.7 [+6.7, +15.1] |

## T2 test videos, support within 8 squares of the start
488 (support, query) pairs, 12 set(s), mean coverage of query pieces by the support classes 100%

| method | squares % | pieces right % | exact boards % | flips | type-only | colour-only | read-empty | empty-read-piece | ECE | d pieces (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 99.3 | 98.0 | 67.2 | 0 | 142 | 43 | 24 | 15 | 0.002 | - | - |
| ncc_alone | 57.4 | 34.7 | 0.0 | 35 | 1908 | 369 | 4271 | 6252 | 0.317 | -63.1 [-67.6, -58.0] | -67.0 [-81.8, -53.2] |
| ncc_fused | 99.3 | 98.0 | 67.4 | 0 | 144 | 45 | 25 | 10 | 0.002 | -0.0 [-0.2, +0.1] | +0.2 [-1.9, +2.2] |
| dino_alone | 54.9 | 30.3 | 0.0 | 3 | 2310 | 272 | 4606 | 6562 | 0.121 | -67.7 [-69.9, -65.6] | -67.4 [-81.9, -53.8] |
| dino_fused | 99.3 | 98.1 | 67.6 | 0 | 139 | 44 | 23 | 13 | 0.002 | +0.0 [-0.0, +0.1] | +0.4 [-0.5, +1.5] |
| one_alone | 99.2 | 98.0 | 61.9 | 0 | 148 | 59 | 6 | 49 | 0.004 | -0.0 [-0.5, +0.6] | -5.6 [-16.7, +5.2] |
| one_fused | 99.3 | 98.1 | 66.8 | 0 | 138 | 45 | 13 | 31 | 0.003 | +0.1 [+0.0, +0.3] | -0.4 [-4.1, +2.3] |
| few_alone | 99.2 | 98.2 | 65.0 | 0 | 139 | 49 | 7 | 47 | 0.004 | +0.2 [-0.3, +0.8] | -2.5 [-11.8, +7.6] |
| few_fused | 99.3 | 98.2 | 67.0 | 0 | 135 | 45 | 13 | 32 | 0.003 | +0.2 [+0.0, +0.3] | -0.3 [-4.7, +2.5] |
| ttt_alone | 99.2 | 97.9 | 65.6 | 0 | 149 | 53 | 20 | 19 | 0.002 | -0.1 [-0.4, +0.1] | -1.6 [-5.2, +2.3] |
| ttt_fused | 99.3 | 98.0 | 66.8 | 0 | 148 | 40 | 24 | 16 | 0.004 | -0.0 [-0.2, +0.1] | -0.4 [-3.1, +2.0] |
| icl_alone | 99.5 | 98.8 | 79.7 | 0 | 63 | 48 | 20 | 15 | 0.015 | +0.7 [+0.1, +1.4] | +11.9 [+1.7, +22.9] |
| icl_fused | 99.5 | 98.7 | 79.3 | 0 | 67 | 46 | 21 | 13 | 0.003 | +0.7 [+0.1, +1.4] | +11.7 [+2.2, +22.4] |
| few_fused_WRONGSET | 99.3 | 98.2 | 68.0 | 0 | 130 | 44 | 13 | 30 | 0.003 | +0.2 [+0.0, +0.5] | +0.8 [-3.2, +4.0] |
| icl_alone_WRONGSET | 99.5 | 98.7 | 79.5 | 0 | 64 | 49 | 20 | 15 | 0.015 | +0.7 [+0.1, +1.4] | +12.2 [+1.2, +23.7] |
| icl_fused_WRONGSET | 99.5 | 98.7 | 79.1 | 0 | 67 | 48 | 20 | 14 | 0.003 | +0.7 [+0.1, +1.4] | +11.4 [+1.6, +22.6] |

## T2 test videos, all (support = closest to the start)
1916 (support, query) pairs, 51 set(s), mean coverage of query pieces by the support classes 100%

| method | squares % | pieces right % | exact boards % | flips | type-only | colour-only | read-empty | empty-read-piece | ECE | d pieces (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 99.5 | 98.7 | 77.0 | 0 | 338 | 84 | 121 | 50 | 0.002 | - | - |
| ncc_alone | 60.6 | 39.7 | 0.0 | 67 | 6764 | 1000 | 15626 | 23439 | 0.317 | -59.0 [-61.8, -56.0] | -77.1 [-83.0, -70.8] |
| ncc_fused | 99.5 | 98.7 | 77.0 | 0 | 323 | 86 | 127 | 48 | 0.002 | +0.0 [-0.0, +0.1] | -0.0 [-0.8, +0.8] |
| dino_alone | 56.4 | 33.2 | 0.0 | 22 | 7523 | 1302 | 17303 | 25812 | 0.121 | -65.5 [-67.1, -63.7] | -76.9 [-82.3, -70.9] |
| dino_fused | 99.5 | 98.7 | 77.1 | 0 | 325 | 85 | 122 | 47 | 0.002 | +0.0 [+0.0, +0.1] | +0.2 [-0.2, +0.5] |
| one_alone | 99.4 | 98.6 | 73.9 | 0 | 310 | 213 | 67 | 141 | 0.004 | -0.1 [-0.6, +0.3] | -3.2 [-8.1, +1.5] |
| one_fused | 99.5 | 98.8 | 77.8 | 0 | 316 | 87 | 86 | 80 | 0.003 | +0.1 [+0.1, +0.2] | +0.8 [-0.5, +2.0] |
| few_alone | 99.5 | 98.7 | 76.3 | 0 | 293 | 173 | 67 | 131 | 0.004 | +0.0 [-0.5, +0.4] | -0.7 [-5.6, +3.7] |
| few_fused | 99.5 | 98.8 | 77.9 | 0 | 310 | 87 | 86 | 82 | 0.003 | +0.2 [+0.1, +0.2] | +0.9 [-0.3, +2.1] |
| ttt_alone | 99.6 | 98.8 | 79.7 | 0 | 299 | 74 | 100 | 56 | 0.002 | +0.2 [+0.0, +0.4] | +2.7 [+0.4, +5.6] |
| ttt_fused | 99.5 | 98.8 | 78.3 | 0 | 314 | 76 | 116 | 52 | 0.004 | +0.1 [-0.0, +0.2] | +1.3 [-0.1, +2.9] |
| icl_alone | 99.7 | 99.1 | 83.2 | 0 | 171 | 92 | 106 | 47 | 0.015 | +0.4 [+0.2, +0.7] | +6.3 [+2.8, +10.4] |
| icl_fused | 99.6 | 99.1 | 82.9 | 0 | 180 | 86 | 108 | 45 | 0.003 | +0.4 [+0.2, +0.6] | +5.8 [+2.9, +9.6] |
| few_fused_WRONGSET | 99.5 | 98.8 | 77.3 | 0 | 329 | 86 | 87 | 80 | 0.003 | +0.1 [+0.0, +0.2] | +0.3 [-0.9, +1.4] |
| icl_alone_WRONGSET | 99.7 | 99.1 | 83.2 | 0 | 173 | 92 | 106 | 47 | 0.015 | +0.4 [+0.2, +0.6] | +6.2 [+3.1, +9.9] |
| icl_fused_WRONGSET | 99.6 | 99.1 | 82.8 | 0 | 181 | 88 | 108 | 46 | 0.003 | +0.4 [+0.2, +0.6] | +5.7 [+2.6, +9.5] |

## T4 Fenit, reference-board support (5 supports)
1490 (support, query) pairs, 1 set(s), mean coverage of query pieces by the support classes 76%

| method | squares % | pieces right % | exact boards % | flips | type-only | colour-only | read-empty | empty-read-piece | ECE | d pieces (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 95.7 | 81.1 | 41.9 | 40 | 1348 | 1928 | 85 | 225 | 0.039 | - | - |
| ncc_alone | 68.1 | 7.3 | 0.0 | 123 | 1981 | 686 | 14724 | 11604 | 0.246 | -73.9 [-77.0, -70.6] | -41.9 [-47.4, -36.3] |
| ncc_fused | 95.8 | 80.9 | 41.7 | 46 | 1338 | 1921 | 189 | 135 | 0.039 | -0.3 [-0.5, -0.1] | -0.2 [-1.8, +1.5] |
| dino_alone | 71.2 | 8.1 | 0.0 | 98 | 1785 | 841 | 15151 | 8822 | 0.080 | -73.0 [-75.9, -69.7] | -41.9 [-47.7, -36.2] |
| dino_fused | 95.8 | 81.3 | 43.1 | 43 | 1286 | 1955 | 136 | 180 | 0.039 | +0.1 [-0.1, +0.4] | +1.1 [-0.8, +3.3] |
| one_alone | 90.3 | 57.2 | 8.3 | 81 | 3377 | 3689 | 130 | 556 | 0.069 | -23.9 [-25.9, -22.0] | -33.6 [-38.7, -28.2] |
| one_fused | 95.7 | 81.5 | 41.1 | 43 | 1309 | 1989 | 35 | 311 | 0.042 | +0.3 [+0.0, +0.6] | -0.9 [-2.8, +1.1] |
| few_alone | 90.4 | 57.3 | 10.4 | 71 | 3370 | 3734 | 104 | 477 | 0.068 | -23.8 [-25.8, -21.8] | -31.4 [-36.4, -26.4] |
| few_fused | 95.7 | 81.5 | 41.1 | 42 | 1303 | 1984 | 43 | 298 | 0.041 | +0.3 [+0.1, +0.6] | -0.9 [-2.8, +1.0] |
| ttt_alone | 95.2 | 78.8 | 24.2 | 34 | 1699 | 1999 | 67 | 261 | 0.037 | -2.4 [-3.0, -1.8] | -17.8 [-21.2, -14.7] |
| ttt_fused | 95.8 | 81.2 | 40.6 | 41 | 1381 | 1873 | 92 | 210 | 0.044 | +0.1 [-0.1, +0.3] | -1.4 [-3.0, +0.3] |
| icl_alone | 96.2 | 82.3 | 55.2 | 55 | 1104 | 1892 | 160 | 60 | 0.020 | +1.1 [+0.5, +1.8] | +13.3 [+8.9, +17.9] |
| icl_fused | 96.1 | 82.2 | 52.6 | 50 | 1131 | 1881 | 148 | 87 | 0.044 | +1.0 [+0.5, +1.6] | +10.6 [+6.4, +14.6] |
| few_fused_WRONGSET | 95.7 | 81.2 | 39.3 | 45 | 1342 | 1968 | 30 | 330 | 0.043 | +0.1 [-0.3, +0.4] | -2.7 [-5.4, -0.3] |
| icl_alone_WRONGSET | 96.2 | 82.4 | 55.6 | 55 | 1084 | 1878 | 155 | 60 | 0.020 | +1.3 [+0.6, +1.9] | +13.6 [+8.9, +18.0] |
| icl_fused_WRONGSET | 96.1 | 82.3 | 52.6 | 50 | 1128 | 1878 | 140 | 90 | 0.044 | +1.1 [+0.5, +1.7] | +10.7 [+6.6, +14.9] |

## T4 ChessQ, reference-board support (leave-one-out, per collection)
88 (support, query) pairs, 6 set(s), mean coverage of query pieces by the support classes 91%

| method | squares % | pieces right % | exact boards % | flips | type-only | colour-only | read-empty | empty-read-piece | ECE | d pieces (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 96.5 | 88.9 | 36.4 | 0 | 193 | 0 | 0 | 5 | 0.039 | - | - |
| ncc_alone | 56.0 | 8.3 | 0.0 | 8 | 309 | 56 | 1099 | 888 | 0.246 | -79.9 [-90.5, -64.4] | -37.3 [-75.7, -5.7] |
| ncc_fused | 96.4 | 88.6 | 33.0 | 0 | 189 | 0 | 4 | 4 | 0.039 | -0.3 [-1.6, +0.9] | -3.7 [-11.9, +2.4] |
| dino_alone | 55.1 | 13.0 | 0.0 | 8 | 289 | 124 | 922 | 1021 | 0.080 | -75.1 [-83.5, -60.4] | -36.7 [-75.7, -4.5] |
| dino_fused | 96.6 | 89.4 | 39.8 | 0 | 179 | 0 | 1 | 5 | 0.039 | +0.6 [-0.7, +2.1] | +3.4 [+0.0, +9.1] |
| one_alone | 94.7 | 85.9 | 13.6 | 0 | 214 | 23 | 1 | 54 | 0.069 | -2.9 [-7.5, +2.0] | -22.9 [-45.7, -2.9] |
| one_fused | 96.5 | 89.1 | 35.2 | 0 | 184 | 0 | 1 | 6 | 0.042 | +0.3 [-1.0, +1.9] | -1.1 [-6.9, +5.7] |
| few_alone | 95.9 | 87.2 | 20.5 | 0 | 186 | 29 | 1 | 8 | 0.068 | -1.4 [-6.2, +4.5] | -16.0 [-44.3, +9.1] |
| few_fused | 96.5 | 89.0 | 35.2 | 0 | 185 | 0 | 1 | 6 | 0.041 | +0.3 [-1.2, +2.4] | -0.9 [-10.2, +9.5] |
| ttt_alone | 97.4 | 91.9 | 39.8 | 0 | 132 | 0 | 7 | 6 | 0.037 | +3.5 [-0.9, +9.7] | +2.9 [-7.7, +13.1] |
| ttt_fused | 96.8 | 89.8 | 37.5 | 0 | 176 | 0 | 0 | 6 | 0.044 | +0.9 [-0.3, +2.4] | +1.1 [-3.0, +6.5] |
| icl_alone | 96.8 | 90.0 | 47.7 | 0 | 168 | 0 | 1 | 4 | 0.020 | +1.3 [+0.2, +3.8] | +11.4 [+0.0, +23.1] |
| icl_fused | 96.9 | 90.0 | 45.5 | 0 | 169 | 0 | 0 | 4 | 0.044 | +1.2 [+0.2, +2.7] | +9.1 [+0.0, +18.2] |
| few_fused_WRONGSET | 96.6 | 89.3 | 36.4 | 0 | 185 | 0 | 0 | 6 | 0.043 | +0.5 [+0.0, +1.2] | +0.0 [+0.0, +0.0] |
| icl_alone_WRONGSET | 96.9 | 90.0 | 50.0 | 0 | 163 | 0 | 1 | 4 | 0.020 | +1.3 [+0.0, +4.3] | +13.3 [+0.0, +28.6] |
| icl_fused_WRONGSET | 96.9 | 90.1 | 45.5 | 0 | 168 | 0 | 0 | 4 | 0.044 | +1.4 [+0.2, +3.8] | +8.9 [+0.0, +18.2] |

## T4 LaCrosse, reference-board support (leave-one-out)
132 (support, query) pairs, 1 set(s), mean coverage of query pieces by the support classes 97%

| method | squares % | pieces right % | exact boards % | flips | type-only | colour-only | read-empty | empty-read-piece | ECE | d pieces (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 85.5 | 61.7 | 8.3 | 0 | 1133 | 0 | 88 | 0 | 0.039 | - | - |
| ncc_alone | 48.7 | 8.3 | 0.0 | 12 | 438 | 105 | 2128 | 1412 | 0.246 | -53.1 [-71.3, -31.7] | -8.4 [-25.0, +0.0] |
| ncc_fused | 85.7 | 62.3 | 11.4 | 0 | 1093 | 0 | 111 | 0 | 0.039 | +0.5 [-0.6, +1.8] | +3.1 [+0.0, +9.1] |
| dino_alone | 50.5 | 11.9 | 0.0 | 11 | 537 | 138 | 1816 | 1373 | 0.080 | -49.3 [-65.2, -30.9] | -8.1 [-25.0, +0.0] |
| dino_fused | 85.7 | 62.2 | 10.6 | 0 | 1109 | 0 | 96 | 0 | 0.039 | +0.5 [-0.3, +1.4] | +2.2 [+0.0, +6.1] |
| one_alone | 76.7 | 54.7 | 3.0 | 0 | 1353 | 21 | 62 | 523 | 0.069 | -6.8 [-14.5, +2.2] | -5.2 [-20.5, +3.0] |
| one_fused | 85.9 | 62.8 | 12.1 | 0 | 1102 | 0 | 86 | 0 | 0.042 | +1.1 [+0.1, +2.1] | +3.8 [+0.0, +9.8] |
| few_alone | 82.9 | 55.4 | 3.0 | 0 | 1345 | 12 | 63 | 23 | 0.068 | -6.1 [-15.4, +4.1] | -5.1 [-19.7, +3.0] |
| few_fused | 86.0 | 62.9 | 12.9 | 0 | 1097 | 0 | 85 | 0 | 0.041 | +1.3 [+0.2, +2.3] | +4.4 [+0.0, +12.1] |
| ttt_alone | 85.8 | 63.2 | 6.8 | 0 | 1097 | 1 | 73 | 28 | 0.037 | +1.6 [-3.6, +6.9] | -1.5 [-12.1, +6.8] |
| ttt_fused | 86.4 | 64.0 | 15.9 | 0 | 1062 | 0 | 87 | 0 | 0.044 | +2.3 [+1.0, +3.7] | +7.8 [+0.0, +18.2] |
| icl_alone | 87.1 | 65.9 | 25.0 | 0 | 982 | 0 | 106 | 0 | 0.020 | +4.1 [+1.0, +7.1] | +16.3 [+0.0, +41.7] |
| icl_fused | 86.7 | 64.7 | 25.0 | 0 | 1026 | 0 | 99 | 0 | 0.044 | +2.9 [+0.3, +5.6] | +16.4 [+0.0, +41.7] |
| few_fused_WRONGSET | 85.5 | 61.7 | 8.3 | 0 | 1155 | 0 | 66 | 0 | 0.043 | -0.0 [-1.0, +1.0] | +0.0 [+0.0, +0.0] |
| icl_alone_WRONGSET | 87.2 | 66.2 | 25.0 | 0 | 968 | 0 | 110 | 0 | 0.020 | +4.4 [+1.1, +7.7] | +17.0 [+0.0, +41.7] |
| icl_fused_WRONGSET | 86.7 | 64.8 | 25.0 | 0 | 1023 | 0 | 99 | 0 | 0.044 | +3.1 [+0.4, +6.0] | +16.5 [+0.0, +41.7] |

## Verdict (2026-11-25, honest)

Question: does showing the reader ONE labelled image of the set (the start position, or any labelled board) help it read other boards of that set?

1. **Template matching (NCC, generic DINOv2 features), one-shot, few-shot prototypes in the reader embedding: no.** Alone they are worse than the reader (Fenit exact-start support: pieces right 81.0% base, one-shot 77.5, few-shot 79.2, NCC 17.8). Fused with the base reader they move pieces right by -0.3 to +0.3 on Fenit and +0.1 to +0.2 on the 51 test videos, within the noise or too small to matter. The colour-only errors that dominate Fenit (about 385-410 squares) do not change with any support method, so the labelled support does not fix the colour problem.
2. **Test-time training of the head: no, mixed.** Fenit -0.9 [-1.3, -0.5] fused; ChessQ +1.0 [-0.3, +2.5]; LaCrosse +2.3 [+1.0, +3.7]; videos +0.1. Only the head was adapted (no LoRA on trunk blocks; not run).
3. **In-context model v1/v2 (board-context transformer): gains are real but are NOT set adaptation.** Fenit exact boards 41.9 to 55.0 (v1) / 50.7 (v2), pieces right +1.2 / +0.6; 51 videos exact +6.3 / +4.1. The wrong-set control (support from another set) gives the same numbers, so the model does not match the query's look to the support. It does read the support's COLOUR LABELS (with support and truth colour-swapped, v2 still scores 81.3% on Fenit against 81.6% unswapped), but it transfers a generic polarity, not set-specific appearance. The audit below shows the gain comes largely from a learned position prior.
4. **In-context v3 (per-square, no board context, so no position statistics): about nothing.** Fenit +0.4 [-0.0, +0.8] pieces right, exact 43.6% (+1.7 [-0.7, +4.4]); wrong-set support scores the same (81.7%); videos +0.0. So once the board-level prior is removed, the support gives no measurable gain.
5. **Bottom line:** with this reader, a labelled image of the set (start or any position) does not improve reading of other boards of the set. The one method that improves exact boards does so through a learned position prior that the user's rule disallows, and which the audit shows can push unusual real positions toward typical ones.

Cost: all methods except in-context run in milliseconds per board on cached embeddings; extracting the embeddings is about 0.45 s per view on the shared GPU (3047 views in 1341 s); per-method timing was not benchmarked separately. User effort: one image of the set plus 64 square labels (or one tap if it is the start position).

Caveats: Fenit is ONE set, and the colour problem there (one set with orange 'white' pieces) is the case support should have fixed, yet did not; video supports share the query camera; the val videos used for tuning are nearly saturated (base 98.6%), so fusion weights are weakly determined; LaCrosse and ChessQ have 1 and 6 sets. User pairs (sets A-D) are not scored: the user has not finished confirming labels.

## Position-prior audit of the in-context model

Pairs = (support, query) pairs of the eval set. `harm` = base right and in-context wrong; `fix` = the reverse. `typ_*` = squares the model changed on boards where it reduced the impossible-configuration score; `unsupported` = the base reader gave the new class under 20% probability (the pixels did not back it).


### icl_v1

| category of the TRUE board | pairs | exact base to model | board harm / fix | square harm / fix | boards made more / less typical | model-impossible boards (base) | typ. changes: correct, pixels-unsupported (unsupp. correct / unsupp. broke a right read) |
|---|---|---|---|---|---|---|---|
| endgame (<= 6 pieces) | 500 | 219 to 306 | 0 / 87 | 58 / 197 | 195 / 0 | 147 (247) | 168/273, 231 (138 / 49) |
| extra queen (2+ queens of one colour) | 14 | 6 to 9 | 0 / 3 | 1 / 5 | 4 / 0 | 1 (5) | 4/5, 2 (2 / 0) |
| ordinary | 3232 | 2026 to 2301 | 66 / 341 | 352 / 972 | 563 / 94 | 477 (804) | 650/1094, 710 (398 / 112) |
| true board breaks the rules (rank-1/8 pawn, king count, >8 pawns) | 178 | 17 to 40 | 0 / 23 | 65 / 115 | 102 / 17 | 121 (167) | 72/283, 181 (34 / 42) |

### icl_v2

| category of the TRUE board | pairs | exact base to model | board harm / fix | square harm / fix | boards made more / less typical | model-impossible boards (base) | typ. changes: correct, pixels-unsupported (unsupp. correct / unsupp. broke a right read) |
|---|---|---|---|---|---|---|---|
| endgame (<= 6 pieces) | 500 | 219 to 265 | 0 / 46 | 60 / 146 | 157 / 8 | 182 (247) | 123/222, 171 (93 / 33) |
| extra queen (2+ queens of one colour) | 14 | 6 to 8 | 0 / 2 | 0 / 4 | 4 / 0 | 1 (5) | 4/6, 3 (2 / 0) |
| ordinary | 3232 | 2026 to 2227 | 78 / 279 | 376 / 831 | 463 / 130 | 549 (804) | 540/864, 509 (324 / 76) |
| true board breaks the rules (rank-1/8 pawn, king count, >8 pawns) | 178 | 17 to 45 | 0 / 28 | 37 / 115 | 79 / 28 | 134 (167) | 63/226, 165 (29 / 27) |
