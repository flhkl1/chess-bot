| arm | condition | n | success | 95% CI | first-try success | knock | median err mm | mean time s | max tilt |
|---|---|---|---|---|---|---|---|---|---|
| ext:140,150 | nowrist retry3 | 20 | 70% | 48-85% | 60% | 1 | 10.4 | 8.3 | 8 |
| ext:140,150 | oracle retry3 | 20 | 70% | 48-85% | 70% | 0 | 2.5 | 7.8 | 8 |
| ext:140,150 | wrist retry3 rot2/tr2 | 37 | 76% | 60-87% | 68% | 2 | 8.5 | 10.9 | 8 |
| ext:140,150 | wrist+adjust retry3 | 40 | 98% | 87-100% | 90% | 0 | 2.9 | 13.4 | 15 |
| ext:140,150 | wrist+adjust retry3 (diverse) | 35 | 83% | 67-92% | 83% | 0 | 2.8 | 10.5 | 15 |
| ext:150,150 | oracle | 20 | 70% | 48-85% | 70% | 1 | 2.3 | 10.0 | 8 |
| ext:150,150 | wrist+adjust | 37 | 54% | 38-69% | 54% | 0 | 1.4 | 9.6 | 15 |
| extended | nowrist | 20 | 30% | 15-52% | 30% | 1 | 7.0 | 6.7 | 15 |
| extended | oracle | 20 | 90% | 70-97% | 90% | 1 | 3.0 | 12.1 | 15 |
| extended | wrist | 37 | 57% | 41-71% | 57% | 0 | 2.0 | 8.8 | 15 |
| extended | wrist rot2/tr2 | 37 | 38% | 24-54% | 38% | 2 | 6.8 | 8.1 | 15 |
| extended | wrist+adjust | 40 | 60% | 45-74% | 60% | 2 | 2.0 | 9.5 | 15 |
| extended | wrist+adjust (diverse) | 26 | 77% | 58-89% | 77% | 2 | 2.8 | 11.1 | 0 |
| extended | wrist+adjust retry3 | 20 | 85% | 64-95% | 75% | 0 | 1.9 | 12.5 | 15 |
| stock | nowrist | 20 | 35% | 18-57% | 35% | 0 | 7.2 | 7.3 | 15 |
| stock | oracle | 20 | 65% | 43-82% | 65% | 0 | 5.8 | 10.6 | 15 |
| stock | wrist | 25 | 52% | 33-70% | 52% | 1 | 4.7 | 10.8 | 15 |
| stock | wrist rot2/tr2 | 28 | 25% | 13-43% | 25% | 6 | 6.4 | 10.5 | 15 |
| stock | wrist+adjust | 26 | 38% | 22-57% | 38% | 3 | 3.5 | 13.2 | 15 |
| stock | wrist+adjust (diverse) | 26 | 27% | 14-46% | 27% | 2 | 4.1 | 11.8 | 8 |
| stock | wrist+adjust retry3 | 43 | 49% | 35-63% | 37% | 0 | 3.6 | 9.8 | 0 |

Per move type (all conditions pooled, per arm):
| arm | kind | n | success |
|---|---|---|---|
| ext:140,150 | capture | 18 | 67% |
| ext:140,150 | castle | 6 | 83% |
| ext:140,150 | normal | 128 | 84% |
| ext:150,150 | capture | 17 | 82% |
| ext:150,150 | normal | 40 | 50% |
| extended | capture | 52 | 37% |
| extended | castle | 1 | 100% |
| extended | normal | 147 | 68% |
| stock | capture | 39 | 23% |
| stock | castle | 2 | 0% |
| stock | normal | 147 | 47% |

Failures by phase: ext:140,150/grasp: 15, ext:140,150/plan_grasp: 4, ext:140,150/plan_place: 2, ext:140,150/verify_source: 2, ext:140,150/verify_target: 5, ext:150,150/carry: 5, ext:150,150/knock: 1, ext:150,150/plan_grasp: 1, ext:150,150/travel_to_pick: 6, ext:150,150/verify_target: 10, extended/carry: 11, extended/grasp: 18, extended/home: 3, extended/knock: 1, extended/plan_grasp: 11, extended/plan_place: 20, extended/travel_to_pick: 2, extended/verify_target: 14, stock/carry: 12, stock/grasp: 21, stock/knock: 4, stock/plan_grasp: 44, stock/plan_place: 15, stock/travel_to_clock: 1, stock/verify_target: 13
