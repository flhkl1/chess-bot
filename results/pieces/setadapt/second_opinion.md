
## Option B: the in-context model as a second opinion that triggers a wrist look

A flagged square = one wrist look. `flags/board` = expected wrist looks per board read; `recall` = share of the base reader's wrong squares that are flagged; `false-flag share` = flags that fall on squares the base had RIGHT; `base-right squares flagged` = share of all base-right squares flagged. `boards fully covered` = boards whose every base error is flagged (those would be fully repaired by looks). The `no model` rows flag squares where the base reader itself is unsure and need no extra model.


### Fenit start support (T1)

| rule | flags/board | base errors/board | recall | false-flag share | base-right squares flagged | boards fully covered (of boards with an error) |
|---|---|---|---|---|---|---|
| no model: base p<0.9 | 1.72 | 2.72 | 32% | 49% | 1.4% | 40 of 173 |
| no model: base p<0.99 | 4.18 | 2.72 | 62% | 60% | 4.1% | 83 of 173 |
| v1: model disagrees | 0.89 | 2.72 | 26% | 22% | 0.3% | 50 of 173 |
| v1: model disagrees AND base p<0.9 | 0.60 | 2.72 | 18% | 18% | 0.2% | 28 of 173 |
| v1: model disagrees AND base p<0.99 | 0.84 | 2.72 | 25% | 20% | 0.3% | 46 of 173 |
| v2: model disagrees | 0.74 | 2.72 | 19% | 28% | 0.3% | 34 of 173 |
| v2: model disagrees AND base p<0.9 | 0.57 | 2.72 | 16% | 24% | 0.2% | 23 of 173 |
| v2: model disagrees AND base p<0.99 | 0.71 | 2.72 | 19% | 27% | 0.3% | 32 of 173 |
| v3: model disagrees | 0.48 | 2.72 | 13% | 26% | 0.2% | 15 of 173 |
| v3: model disagrees AND base p<0.9 | 0.45 | 2.72 | 12% | 26% | 0.2% | 13 of 173 |
| v3: model disagrees AND base p<0.99 | 0.48 | 2.72 | 13% | 26% | 0.2% | 15 of 173 |

### test videos (T2)

| rule | flags/board | base errors/board | recall | false-flag share | base-right squares flagged | boards fully covered (of boards with an error) |
|---|---|---|---|---|---|---|
| no model: base p<0.9 | 0.43 | 0.32 | 53% | 60% | 0.4% | 208 of 441 |
| no model: base p<0.99 | 1.25 | 0.32 | 76% | 81% | 1.6% | 321 of 441 |
| v1: model disagrees | 0.16 | 0.32 | 42% | 16% | 0.0% | 169 of 441 |
| v1: model disagrees AND base p<0.9 | 0.12 | 0.32 | 31% | 17% | 0.0% | 122 of 441 |
| v1: model disagrees AND base p<0.99 | 0.15 | 0.32 | 40% | 16% | 0.0% | 159 of 441 |
| v2: model disagrees | 0.15 | 0.32 | 36% | 24% | 0.1% | 147 of 441 |
| v2: model disagrees AND base p<0.9 | 0.12 | 0.32 | 30% | 23% | 0.0% | 117 of 441 |
| v2: model disagrees AND base p<0.99 | 0.15 | 0.32 | 35% | 25% | 0.1% | 141 of 441 |
| v3: model disagrees | 0.10 | 0.32 | 21% | 37% | 0.1% | 69 of 441 |
| v3: model disagrees AND base p<0.9 | 0.10 | 0.32 | 20% | 35% | 0.1% | 66 of 441 |
| v3: model disagrees AND base p<0.99 | 0.10 | 0.32 | 21% | 37% | 0.1% | 69 of 441 |

### Fenit reference board (T4)

| rule | flags/board | base errors/board | recall | false-flag share | base-right squares flagged | boards fully covered (of boards with an error) |
|---|---|---|---|---|---|---|
| no model: base p<0.9 | 1.73 | 2.72 | 32% | 49% | 1.4% | 200 of 865 |
| no model: base p<0.99 | 4.18 | 2.72 | 62% | 60% | 4.1% | 418 of 865 |
| v1: model disagrees | 0.90 | 2.72 | 26% | 22% | 0.3% | 254 of 865 |
| v1: model disagrees AND base p<0.9 | 0.61 | 2.72 | 18% | 19% | 0.2% | 136 of 865 |
| v1: model disagrees AND base p<0.99 | 0.85 | 2.72 | 25% | 20% | 0.3% | 234 of 865 |
| v2: model disagrees | 0.84 | 2.72 | 23% | 25% | 0.3% | 191 of 865 |
| v2: model disagrees AND base p<0.9 | 0.60 | 2.72 | 17% | 22% | 0.2% | 119 of 865 |
| v2: model disagrees AND base p<0.99 | 0.79 | 2.72 | 22% | 24% | 0.3% | 182 of 865 |
| v3: model disagrees | 1.68 | 2.72 | 20% | 67% | 1.8% | 123 of 865 |
| v3: model disagrees AND base p<0.9 | 0.54 | 2.72 | 15% | 27% | 0.2% | 87 of 865 |
| v3: model disagrees AND base p<0.99 | 0.74 | 2.72 | 18% | 33% | 0.4% | 123 of 865 |

### ChessQ (T4)

| rule | flags/board | base errors/board | recall | false-flag share | base-right squares flagged | boards fully covered (of boards with an error) |
|---|---|---|---|---|---|---|
| no model: base p<0.9 | 2.07 | 2.25 | 54% | 41% | 1.4% | 20 of 56 |
| no model: base p<0.99 | 5.00 | 2.25 | 78% | 65% | 5.3% | 28 of 56 |
| v1: model disagrees | 1.23 | 2.25 | 40% | 27% | 0.5% | 16 of 56 |
| v1: model disagrees AND base p<0.9 | 0.80 | 2.25 | 29% | 19% | 0.2% | 12 of 56 |
| v1: model disagrees AND base p<0.99 | 1.07 | 2.25 | 35% | 27% | 0.5% | 12 of 56 |
| v2: model disagrees | 0.99 | 2.25 | 40% | 9% | 0.1% | 15 of 56 |
| v2: model disagrees AND base p<0.9 | 0.80 | 2.25 | 31% | 11% | 0.1% | 15 of 56 |
| v2: model disagrees AND base p<0.99 | 0.94 | 2.25 | 38% | 10% | 0.1% | 15 of 56 |
| v3: model disagrees | 0.80 | 2.25 | 27% | 24% | 0.3% | 11 of 56 |
| v3: model disagrees AND base p<0.9 | 0.70 | 2.25 | 23% | 27% | 0.3% | 11 of 56 |
| v3: model disagrees AND base p<0.99 | 0.80 | 2.25 | 27% | 24% | 0.3% | 11 of 56 |

### LaCrosse (T4)

| rule | flags/board | base errors/board | recall | false-flag share | base-right squares flagged | boards fully covered (of boards with an error) |
|---|---|---|---|---|---|---|
| no model: base p<0.9 | 5.50 | 9.25 | 43% | 27% | 2.7% | 22 of 121 |
| no model: base p<0.99 | 10.75 | 9.25 | 68% | 41% | 8.1% | 22 of 121 |
| v1: model disagrees | 3.30 | 9.25 | 32% | 10% | 0.6% | 22 of 121 |
| v1: model disagrees AND base p<0.9 | 2.52 | 9.25 | 24% | 10% | 0.5% | 22 of 121 |
| v1: model disagrees AND base p<0.99 | 3.18 | 9.25 | 31% | 10% | 0.6% | 22 of 121 |
| v2: model disagrees | 2.64 | 9.25 | 27% | 5% | 0.3% | 22 of 121 |
| v2: model disagrees AND base p<0.9 | 2.07 | 9.25 | 22% | 3% | 0.1% | 22 of 121 |
| v2: model disagrees AND base p<0.99 | 2.56 | 9.25 | 26% | 6% | 0.3% | 22 of 121 |
| v3: model disagrees | 1.45 | 9.25 | 14% | 9% | 0.2% | 11 of 121 |
| v3: model disagrees AND base p<0.9 | 1.45 | 9.25 | 14% | 9% | 0.2% | 11 of 121 |
| v3: model disagrees AND base p<0.99 | 1.45 | 9.25 | 14% | 9% | 0.2% | 11 of 121 |
