# Set adaptation results (cb-9r03)

Numbers are on boards NOT used for any choice. `alone` = the method only; `fused` = log-linear with the base reader (weight fixed on the tune videos). CI = paired cluster bootstrap 95% of (method - base).


## T1 Fenit, exact-start support (1 set, 298 boards)
298 (support, query) pairs, 1 set(s), mean coverage of query pieces by the support classes 100%

| method | squares % | pieces right % | exact boards % | flips | type-only | colour-only | read-empty | empty-read-piece | ECE | d pieces (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 95.7 | 81.0 | 41.9 | 8 | 269 | 387 | 17 | 45 | nan | - | - |
| head-only TTT (trunk LoRA not run), alone | 95.2 | 78.5 | 25.8 | 8 | 367 | 367 | 19 | 39 | nan | -2.6 [-3.2, -2.0] | -16.1 [-20.8, -11.4] |
| head-only TTT (trunk LoRA not run), + base | 95.6 | 80.2 | 36.6 | 9 | 299 | 381 | 19 | 38 | nan | -0.9 [-1.3, -0.5] | -5.4 [-8.1, -2.7] |
| head-only TTT, WRONG-set support, alone | 94.6 | 77.4 | 19.8 | 8 | 441 | 382 | 3 | 111 | nan | -3.7 [-4.4, -2.9] | -22.1 [-26.8, -17.8] |
| head-only TTT, WRONG-set support, + base | 95.6 | 80.7 | 38.6 | 8 | 290 | 393 | 10 | 51 | nan | -0.3 [-0.7, +0.1] | -3.3 [-6.0, -0.7] |
| head-only TTT, 2nd wrong set, + base | 95.6 | 80.5 | 38.3 | 8 | 290 | 384 | 17 | 45 | nan | -0.5 [-0.9, -0.2] | -3.7 [-6.0, -1.7] |
| head-only TTT, 3rd wrong set, + base | 95.8 | 81.2 | 41.6 | 8 | 265 | 384 | 17 | 44 | nan | +0.2 [-0.0, +0.5] | -0.4 [-1.7, +0.7] |

## T4 Fenit, reference-board support (5 supports)
1490 (support, query) pairs, 1 set(s), mean coverage of query pieces by the support classes 76%

| method | squares % | pieces right % | exact boards % | flips | type-only | colour-only | read-empty | empty-read-piece | ECE | d pieces (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 95.7 | 81.1 | 41.9 | 40 | 1348 | 1928 | 85 | 225 | nan | - | - |
| head-only TTT (trunk LoRA not run), alone | 95.2 | 78.8 | 24.2 | 34 | 1699 | 1999 | 67 | 261 | nan | -2.4 [-3.0, -1.8] | -17.7 [-21.5, -13.9] |
| head-only TTT (trunk LoRA not run), + base | 95.8 | 81.2 | 40.6 | 41 | 1381 | 1873 | 92 | 210 | nan | +0.1 [-0.1, +0.3] | -1.4 [-2.9, +0.1] |
| head-only TTT, WRONG-set support, alone | 95.5 | 80.1 | 34.0 | 47 | 1589 | 1950 | 122 | 195 | nan | -1.1 [-1.6, -0.6] | -7.9 [-10.7, -5.2] |
| head-only TTT, WRONG-set support, + base | 95.8 | 81.5 | 40.4 | 44 | 1291 | 1964 | 86 | 228 | nan | +0.3 [+0.1, +0.6] | -1.5 [-3.0, -0.3] |
| head-only TTT, 2nd wrong set, + base | 95.7 | 81.1 | 40.0 | 44 | 1362 | 1929 | 72 | 280 | nan | -0.0 [-0.2, +0.2] | -2.0 [-3.7, -0.6] |
| head-only TTT, 3rd wrong set, + base | 95.7 | 81.1 | 41.7 | 40 | 1354 | 1920 | 89 | 221 | nan | -0.1 [-0.2, +0.1] | -0.2 [-1.1, +0.7] |

## T4 ChessQ, reference-board support (leave-one-out, per collection)
88 (support, query) pairs, 6 set(s), mean coverage of query pieces by the support classes 91%

| method | squares % | pieces right % | exact boards % | flips | type-only | colour-only | read-empty | empty-read-piece | ECE | d pieces (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 96.5 | 88.9 | 36.4 | 0 | 193 | 0 | 0 | 5 | nan | - | - |
| head-only TTT (trunk LoRA not run), alone | 97.4 | 91.9 | 39.8 | 0 | 132 | 0 | 7 | 6 | nan | +3.4 [-0.9, +9.9] | +3.0 [-7.1, +13.7] |
| head-only TTT (trunk LoRA not run), + base | 96.8 | 89.8 | 37.5 | 0 | 176 | 0 | 0 | 6 | nan | +1.0 [-0.4, +2.5] | +1.2 [-2.7, +6.6] |
| head-only TTT, WRONG-set support, alone | 95.7 | 86.3 | 8.0 | 0 | 203 | 29 | 2 | 6 | nan | -2.6 [-8.5, +2.9] | -28.5 [-65.9, -1.9] |
| head-only TTT, WRONG-set support, + base | 96.4 | 88.7 | 33.0 | 0 | 192 | 0 | 0 | 6 | nan | -0.1 [-1.5, +1.5] | -3.3 [-9.1, +2.9] |
| head-only TTT, 2nd wrong set, + base | 96.6 | 89.2 | 38.6 | 0 | 185 | 0 | 1 | 6 | nan | +0.3 [-0.1, +1.0] | +2.2 [+0.0, +4.5] |
| head-only TTT, 3rd wrong set, + base | 96.5 | 89.1 | 38.6 | 0 | 189 | 0 | 0 | 6 | nan | +0.2 [-0.2, +0.9] | +2.2 [+0.0, +6.5] |

## T4 LaCrosse, reference-board support (leave-one-out)
132 (support, query) pairs, 1 set(s), mean coverage of query pieces by the support classes 97%

| method | squares % | pieces right % | exact boards % | flips | type-only | colour-only | read-empty | empty-read-piece | ECE | d pieces (CI) | d exact (CI) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 85.5 | 61.7 | 8.3 | 0 | 1133 | 0 | 88 | 0 | nan | - | - |
| head-only TTT (trunk LoRA not run), alone | 85.8 | 63.2 | 6.8 | 0 | 1097 | 1 | 73 | 28 | nan | +1.5 [-3.5, +6.8] | -1.5 [-12.9, +6.8] |
| head-only TTT (trunk LoRA not run), + base | 86.4 | 64.0 | 15.9 | 0 | 1062 | 0 | 87 | 0 | nan | +2.2 [+0.9, +3.8] | +7.7 [+0.0, +20.5] |
| head-only TTT, WRONG-set support, alone | 85.2 | 60.8 | 9.1 | 0 | 1161 | 0 | 90 | 0 | nan | -0.9 [-2.3, +0.5] | +0.7 [-2.3, +4.5] |
| head-only TTT, WRONG-set support, + base | 85.6 | 61.8 | 9.8 | 0 | 1133 | 0 | 87 | 0 | nan | +0.1 [-0.7, +0.9] | +1.5 [+0.0, +4.5] |
| head-only TTT, 2nd wrong set, + base | 85.5 | 61.5 | 8.3 | 0 | 1140 | 0 | 88 | 0 | nan | -0.2 [-0.7, +0.3] | +0.0 [+0.0, +0.0] |
| head-only TTT, 3rd wrong set, + base | 85.5 | 61.7 | 9.1 | 0 | 1132 | 0 | 89 | 0 | nan | -0.0 [-0.4, +0.4] | +0.8 [+0.0, +2.3] |
