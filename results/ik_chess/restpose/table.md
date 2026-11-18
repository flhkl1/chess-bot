| arm | square mm | border mm | squares partly occluded | fully occluded |
|---|---|---|---|---|
| ext:150,150 | 57.0 | 25 | 0.0% | 0.0% |
| extended | 30.9 | 15 | 0.0% | 0.0% |
| extended | 40.0 | 25 | 0.0% | 0.0% |
| extended | 40.0 | 50 | 0.0% | 0.0% |
| extended | 45.0 | 50 | 0.0% | 0.0% |
| long | 57.0 | 51 | 0.0% | 0.0% |
| short | 26.0 | 15 | 0.0% | 0.0% |
| short | 30.9 | 50 | 0.0% | 0.0% |
| short | 30.0 | 15 | 0.0% | 0.0% |
| short | 30.0 | 25 | 0.0% | 0.0% |
| ext:140,150 | 45.0 | 25 | 0.0% | 0.0% |
| ext:140,150 | 45.0 | 51 | 0.0% | 0.0% |
| ext:140,150 | 57.0 | 15 | 0.0% | 0.0% |
| ext:140,150 | 57.0 | 25 | 0.0% | 0.0% |
| ext:140,150 | 57.0 | 35 | 0.0% | 0.0% |

### ext:140,150, 45 mm squares, 25 mm border, gap 100 mm

| pose | height m | TCP z m | lowest m | radius m | holding tau sum / worst (x stall) | trip s | occluded pts (hidden) / margin px | min clear mm | stand mm | spring N | limp: touches / travel rad / settled | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old tower | 0.682 | 0.674 | 0.022 | 0.492 | 0.77 / 0.51 | 1.60 | 0 / 14 | 63 | 166 | 14.5 | none / 1.79 / False | PASS |
| IK-agent pose | 0.613 | 0.516 | 0.022 | 0.292 | 0.41 / 0.27 | 0.88 | 38 / 8 | 29 | 143 | 0.0 | ["(0, 'board')", "(1, 'board')", "(1, 'piece')"] / 1.40 / False | FAIL: r0 clear 29 mm to board; r1 clear 29 mm to board |
| stock fold | 0.304 | 0.147 | 0.022 | 0.238 | 0.38 / 0.29 | 0.82 | 1177 / 0 | 42 | 63 | 0.0 | none / 0.45 / True | FAIL: occluded 1177 pts |
| ready crane | 0.397 | 0.220 | 0.022 | 0.395 | 0.53 / 0.27 | 0.82 | 78 / 0 | 42 | 166 | 5.1 | ["(0, 'piece')", "(0, 'tray')", "(1, 'tray')"] / 1.01 / False | FAIL: occluded 78 pts; limp(f=0.0) touches [(0, 'piece'), (0, 'tray'), (1, 'tray')] |
| side tuck | 0.386 | 0.004 | -0.016 | 0.178 | 0.28 / 0.15 | 0.89 | 344 / 0 | 33 | 35 | 0.0 | none / 0.75 / True | FAIL: r0 underground: lowest point -16 mm; r1 underground: lowest point -16 mm |
| searched | 0.388 | 0.136 | 0.022 | 0.348 | 0.24 / 0.11 | 1.66 | 0 / 14 | 63 | 166 | 9.1 | none / 0.74 / False | PASS |

### ext:140,150, 45 mm squares, 51 mm border, gap 113 mm

| pose | height m | TCP z m | lowest m | radius m | holding tau sum / worst (x stall) | trip s | occluded pts (hidden) / margin px | min clear mm | stand mm | spring N | limp: touches / travel rad / settled | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old tower | 0.682 | 0.674 | 0.022 | 0.492 | 0.82 / 0.51 | 1.57 | 0 / 10 | 50 | 150 | 14.5 | none / 1.79 / False | PASS |
| IK-agent pose | 0.613 | 0.516 | 0.022 | 0.426 | 0.51 / 0.24 | 0.82 | 22 / 0 | 18 | 119 | 5.1 | ["(0, 'robot1')", "(1, 'board')", "(1, 'robot0')"] / 1.48 / False | FAIL: r0 clear 18 mm to board; r1 clear 18 mm to board |
| stock fold | 0.304 | 0.147 | 0.022 | 0.238 | 0.38 / 0.28 | 0.82 | 1203 / 0 | 30 | 73 | 0.0 | none / 0.45 / True | FAIL: occluded 1203 pts; limp(f=0.0) clear 4 mm |
| ready crane | 0.397 | 0.220 | 0.022 | 0.395 | 0.53 / 0.26 | 0.82 | 274 / 0 | 30 | 150 | 5.1 | ["(0, 'board')", "(0, 'piece')", "(1, 'board')"] / 0.82 / False | FAIL: occluded 274 pts; limp(f=0.0) touches [(0, 'board'), (0, 'piece'), (1, 'board')] |
| side tuck | 0.386 | 0.004 | -0.016 | 0.178 | 0.28 / 0.15 | 1.00 | 576 / 0 | 43 | 98 | 0.0 | none / 0.75 / True | FAIL: r0 underground: lowest point -16 mm; r1 underground: lowest point -16 mm |
| searched | 0.369 | 0.156 | 0.022 | 0.587 | 0.53 / 0.27 | 1.22 | 0 / 10 | 30 | 150 | 13.7 | none / 0.73 / False | PASS |

### ext:140,150, 57 mm squares, 15 mm border, gap 100 mm

| pose | height m | TCP z m | lowest m | radius m | holding tau sum / worst (x stall) | trip s | occluded pts (hidden) / margin px | min clear mm | stand mm | spring N | limp: touches / travel rad / settled | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old tower | 0.682 | 0.674 | 0.022 | 0.492 | 0.81 / 0.51 | 1.59 | 0 / 21 | 72 | 208 | 14.5 | none / 1.79 / False | PASS |
| IK-agent pose | 0.613 | 0.516 | 0.022 | 0.292 | 0.48 / 0.30 | 0.83 | 75 / 16 | 39 | 180 | 0.0 | ["(0, 'board')", "(1, 'piece')"] / 1.40 / False | FAIL: occluded 75 pts; limp(f=0.0) touches [(0, 'board'), (1, 'piece')] |
| stock fold | 0.298 | 0.104 | 0.022 | 0.264 | 0.44 / 0.32 | 1.00 | 0 / 7 | 66 | 31 | 0.0 | none / 0.27 / True | PASS |
| ready crane | 0.397 | 0.220 | 0.022 | 0.395 | 0.63 / 0.30 | 0.83 | 129 / 0 | 52 | 208 | 5.1 | ["(0, 'piece')", "(1, 'board')", "(1, 'piece')", "(1, 'tray')"] / 1.07 / False | FAIL: occluded 129 pts; limp(f=0.0) touches [(0, 'piece'), (1, 'board'), (1, 'piece'), (1, 'tray')] |
| side tuck | 0.386 | 0.004 | -0.016 | 0.178 | 0.41 / 0.19 | 0.89 | 229 / 0 | 41 | 71 | 0.0 | none / 0.75 / True | FAIL: r0 underground: lowest point -16 mm; r1 underground: lowest point -16 mm |
| searched | 0.293 | 0.076 | 0.022 | 0.252 | 0.44 / 0.31 | 0.95 | 0 / 11 | 63 | 50 | 0.0 | none / 0.27 / True | PASS |

### ext:140,150, 57 mm squares, 25 mm border, gap 100 mm

| pose | height m | TCP z m | lowest m | radius m | holding tau sum / worst (x stall) | trip s | occluded pts (hidden) / margin px | min clear mm | stand mm | spring N | limp: touches / travel rad / settled | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old tower | 0.682 | 0.674 | 0.022 | 0.492 | 0.81 / 0.51 | 1.59 | 0 / 16 | 63 | 228 | 14.5 | none / 1.79 / False | PASS |
| IK-agent pose | 0.613 | 0.516 | 0.022 | 0.292 | 0.48 / 0.30 | 0.83 | 62 / 4 | 29 | 194 | 0.0 | ["(0, 'board')", "(1, 'piece')"] / 1.40 / False | FAIL: r0 clear 29 mm to board; r1 clear 29 mm to board |
| stock fold | 0.304 | 0.147 | 0.022 | 0.238 | 0.45 / 0.32 | 0.83 | 1105 / 0 | 42 | 123 | 0.0 | none / 0.45 / True | FAIL: occluded 1105 pts |
| ready crane | 0.397 | 0.220 | 0.022 | 0.395 | 0.63 / 0.30 | 0.83 | 269 / 0 | 42 | 228 | 5.1 | ["(0, 'piece')", "(1, 'board')", "(1, 'tray')"] / 1.06 / False | FAIL: occluded 269 pts; limp(f=0.0) touches [(0, 'piece'), (1, 'board'), (1, 'tray')] |
| side tuck | 0.386 | 0.004 | -0.016 | 0.178 | 0.41 / 0.19 | 0.89 | 573 / 0 | 33 | 97 | 0.0 | none / 0.75 / True | FAIL: r0 underground: lowest point -16 mm; r1 underground: lowest point -16 mm |
| searched | 0.369 | 0.156 | 0.022 | 0.587 | 0.59 / 0.31 | 1.22 | 0 / 16 | 56 | 228 | 13.7 | none / 0.73 / False | PASS |

### ext:140,150, 57 mm squares, 35 mm border, gap 100 mm

| pose | height m | TCP z m | lowest m | radius m | holding tau sum / worst (x stall) | trip s | occluded pts (hidden) / margin px | min clear mm | stand mm | spring N | limp: touches / travel rad / settled | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old tower | 0.682 | 0.674 | 0.022 | 0.492 | 0.81 / 0.51 | 1.59 | 0 / 12 | 53 | 234 | 14.5 | none / 1.79 / False | PASS |
| IK-agent pose | 0.613 | 0.516 | 0.022 | 0.292 | 0.48 / 0.30 | 0.83 | 80 / 0 | 20 | 198 | 0.0 | ["(0, 'board')", "(1, 'piece')"] / 1.40 / False | FAIL: r0 clear 20 mm to board; r1 clear 20 mm to board |
| stock fold | 0.304 | 0.147 | 0.022 | 0.238 | 0.45 / 0.32 | 0.83 | 1259 / 0 | 33 | 131 | 0.0 | none / 0.45 / True | FAIL: occluded 1259 pts; limp(f=0.0) clear 7 mm |
| ready crane | 0.397 | 0.220 | 0.022 | 0.395 | 0.63 / 0.30 | 0.83 | 403 / 0 | 33 | 234 | 5.1 | ["(0, 'piece')", "(1, 'board')"] / 0.90 / False | FAIL: occluded 403 pts; limp(f=0.0) touches [(0, 'piece'), (1, 'board')] |
| side tuck | 0.386 | 0.004 | -0.016 | 0.178 | 0.41 / 0.19 | 1.00 | 615 / 0 | 46 | 82 | 0.0 | none / 0.75 / True | FAIL: r0 underground: lowest point -16 mm; r1 underground: lowest point -16 mm |
| searched | 0.369 | 0.156 | 0.022 | 0.587 | 0.59 / 0.31 | 1.22 | 0 / 12 | 46 | 234 | 13.7 | none / 0.73 / False | PASS |
