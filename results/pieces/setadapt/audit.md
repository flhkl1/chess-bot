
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
