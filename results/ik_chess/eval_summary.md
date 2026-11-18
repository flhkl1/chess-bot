| arm | condition | n | success | 95% CI | knock | median err mm | mean time s | max tilt |
|---|---|---|---|---|---|---|---|---|
| ext:150,150 | oracle | 20 | 70% | 48-85% | 1 | 2.3 | 10.0 | 8 |
| ext:150,150 | wrist+adjust | 37 | 54% | 38-69% | 0 | 1.4 | 9.6 | 15 |
| extended | nowrist | 20 | 30% | 15-52% | 1 | 7.0 | 6.7 | 15 |
| extended | oracle | 20 | 90% | 70-97% | 1 | 3.0 | 12.1 | 15 |
| extended | wrist | 37 | 57% | 41-71% | 0 | 2.0 | 8.8 | 15 |
| extended | wrist rot2/tr2 | 37 | 38% | 24-54% | 2 | 6.8 | 8.1 | 15 |
| extended | wrist+adjust | 40 | 60% | 45-74% | 2 | 2.0 | 9.5 | 15 |
| extended | wrist+adjust (diverse) | 26 | 77% | 58-89% | 2 | 2.8 | 11.1 | 0 |
| stock | nowrist | 20 | 35% | 18-57% | 0 | 7.2 | 7.3 | 15 |
| stock | oracle | 20 | 65% | 43-82% | 0 | 5.8 | 10.6 | 15 |
| stock | wrist | 25 | 52% | 33-70% | 1 | 4.7 | 10.8 | 15 |
| stock | wrist rot2/tr2 | 28 | 25% | 13-43% | 6 | 6.4 | 10.5 | 15 |
| stock | wrist+adjust | 26 | 38% | 22-57% | 3 | 3.5 | 13.2 | 15 |
| stock | wrist+adjust (diverse) | 26 | 27% | 14-46% | 2 | 4.1 | 11.8 | 8 |

Per move type (all conditions pooled, per arm):
| arm | kind | n | success |
|---|---|---|---|
| ext:150,150 | capture | 17 | 82% |
| ext:150,150 | normal | 40 | 50% |
| extended | capture | 50 | 34% |
| extended | normal | 130 | 66% |
| stock | capture | 33 | 18% |
| stock | normal | 112 | 46% |

Failures by phase: ext:150,150/carry: 5, ext:150,150/knock: 1, ext:150,150/plan_grasp: 1, ext:150,150/travel_to_pick: 6, ext:150,150/verify_target: 10, extended/carry: 11, extended/grasp: 17, extended/home: 3, extended/knock: 1, extended/plan_grasp: 11, extended/plan_place: 19, extended/travel_to_pick: 2, extended/verify_target: 13, stock/carry: 12, stock/grasp: 21, stock/knock: 4, stock/plan_grasp: 31, stock/plan_place: 7, stock/travel_to_clock: 1, stock/verify_target: 12
