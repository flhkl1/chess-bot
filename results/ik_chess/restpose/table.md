| arm | square mm | border mm | squares partly occluded | fully occluded |
|---|---|---|---|---|
| ext:150,150 | 57.0 | 25 | 0.0% | 0.0% |
| extended | 30.9 | 15 | 0.0% | 0.0% |
| extended | 40.0 | 25 | 0.0% | 0.0% |
| extended | 40.0 | 50 | 0.0% | 0.0% |
| extended | 45.0 | 50 | 0.0% | 0.0% |
| short | 26.0 | 15 | 0.0% | 0.0% |
| short | 30.9 | 50 | 0.0% | 0.0% |
| short | 30.0 | 15 | 0.0% | 0.0% |
| short | 30.0 | 25 | 0.0% | 0.0% |
| ext:140,150 | 45.0 | 25 | 0.0% | 0.0% |
| ext:140,150 | 45.0 | 51 | 0.0% | 0.0% |
| ext:140,150 | 57.0 | 15 | 0.0% | 0.0% |
| ext:140,150 | 57.0 | 25 | 0.0% | 0.0% |
| ext:140,150 | 57.0 | 35 | 0.0% | 0.0% |
| ext:140,150 | 57.0 | 51 | 0.0% | 0.0% |

### ext:140,150, 45 mm squares, 25 mm border, gap 100 mm

| pose | height m | TCP z m | lowest m | radius m | holding tau sum / worst (x stall) | tau per joint pan,lift,elbow,wrist,roll (x stall) | trip s | occluded pts (hidden) / margin px | min clear mm | stand mm | spring N | limp: touches / travel rad / settled | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old tower | 0.682 | 0.674 | 0.022 | 0.492 | 0.77 / 0.51 | [0.003, 0.51, 0.232, 0.022, 0.045] | 1.60 | 0 / 14 | 63 | 166 | 14.5 | none / 1.79 / False | PASS |
| IK-agent pose | 0.613 | 0.516 | 0.022 | 0.292 | 0.41 / 0.27 | [0.003, 0.118, 0.269, 0.049, 0.045] | 0.88 | 38 / 8 | 29 | 143 | 0.0 | ["(0, 'board')", "(1, 'board')", "(1, 'piece')"] / 1.40 / False | FAIL: r0 clear 29 mm to board; r1 clear 29 mm to board |
| stock fold | 0.304 | 0.147 | 0.022 | 0.238 | 0.38 / 0.29 | [0.003, 0.016, 0.285, 0.036, 0.045] | 0.82 | 1177 / 0 | 42 | 63 | 0.0 | none / 0.45 / True | FAIL: occluded 1177 pts |
| ready crane | 0.397 | 0.220 | 0.022 | 0.395 | 0.53 / 0.27 | [0.003, 0.203, 0.267, 0.018, 0.045] | 0.82 | 78 / 0 | 42 | 166 | 5.1 | ["(0, 'piece')", "(0, 'tray')", "(1, 'tray')"] / 1.01 / False | FAIL: occluded 78 pts; limp(f=0.0) touches [(0, 'piece'), (0, 'tray'), (1, 'tray')] |
| side tuck | 0.386 | 0.004 | -0.016 | 0.178 | 0.28 / 0.15 | [0.003, 0.081, 0.154, 0.006, 0.045] | 0.89 | 344 / 0 | 33 | 35 | 0.0 | none / 0.75 / True | FAIL: r0 underground: lowest point -16 mm; r1 underground: lowest point -16 mm |
| searched | 0.392 | 0.021 | 0.014 | 0.243 | 0.16 / 0.05 | [0.003, 0.03, 0.038, 0.051, 0.045] | 1.40 | 0 / 7 | 63 | 166 | 6.1 | none / 0.32 / False | PASS |

### ext:140,150, 45 mm squares, 51 mm border, gap 113 mm

| pose | height m | TCP z m | lowest m | radius m | holding tau sum / worst (x stall) | tau per joint pan,lift,elbow,wrist,roll (x stall) | trip s | occluded pts (hidden) / margin px | min clear mm | stand mm | spring N | limp: touches / travel rad / settled | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old tower | 0.682 | 0.674 | 0.022 | 0.492 | 0.82 / 0.51 | [0.003, 0.51, 0.238, 0.02, 0.05] | 1.57 | 0 / 10 | 50 | 150 | 14.5 | none / 1.79 / False | PASS |
| IK-agent pose | 0.613 | 0.516 | 0.022 | 0.426 | 0.51 / 0.24 | [0.003, 0.185, 0.244, 0.048, 0.05] | 0.82 | 22 / 0 | 18 | 119 | 5.1 | ["(0, 'robot1')", "(1, 'board')", "(1, 'robot0')"] / 1.48 / False | FAIL: r0 clear 18 mm to board; r1 clear 18 mm to board |
| stock fold | 0.304 | 0.147 | 0.022 | 0.238 | 0.38 / 0.28 | [0.003, 0.016, 0.282, 0.035, 0.05] | 0.82 | 1203 / 0 | 30 | 73 | 0.0 | none / 0.45 / True | FAIL: occluded 1203 pts; limp(f=0.0) clear 4 mm |
| ready crane | 0.397 | 0.220 | 0.022 | 0.395 | 0.53 / 0.26 | [0.003, 0.203, 0.264, 0.017, 0.05] | 0.82 | 274 / 0 | 30 | 150 | 5.1 | ["(0, 'board')", "(0, 'piece')", "(1, 'board')"] / 0.82 / False | FAIL: occluded 274 pts; limp(f=0.0) touches [(0, 'board'), (0, 'piece'), (1, 'board')] |
| side tuck | 0.386 | 0.004 | -0.016 | 0.178 | 0.28 / 0.15 | [0.003, 0.081, 0.151, 0.002, 0.05] | 1.00 | 576 / 0 | 43 | 98 | 0.0 | none / 0.75 / True | FAIL: r0 underground: lowest point -16 mm; r1 underground: lowest point -16 mm |
| searched | 0.382 | 0.029 | 0.013 | 0.287 | 0.17 / 0.06 | [0.003, 0.056, 0.015, 0.052, 0.05] | 1.54 | 0 / 8 | 50 | 150 | 11.1 | none / 0.55 / False | PASS |

### ext:140,150, 57 mm squares, 15 mm border, gap 100 mm

| pose | height m | TCP z m | lowest m | radius m | holding tau sum / worst (x stall) | tau per joint pan,lift,elbow,wrist,roll (x stall) | trip s | occluded pts (hidden) / margin px | min clear mm | stand mm | spring N | limp: touches / travel rad / settled | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old tower | 0.682 | 0.674 | 0.022 | 0.492 | 0.81 / 0.51 | [0.005, 0.514, 0.196, 0.1, 0.061] | 1.59 | 0 / 16 | 73 | 208 | 14.5 | none / 1.79 / False | PASS |
| IK-agent pose | 0.613 | 0.516 | 0.022 | 0.292 | 0.48 / 0.30 | [0.005, 0.115, 0.305, 0.06, 0.061] | 0.83 | 39 / 16 | 39 | 180 | 0.0 | ["(0, 'board')", "(1, 'board')", "(1, 'piece')"] / 1.40 / False | FAIL: occluded 39 pts; limp(f=0.0) touches [(0, 'board'), (1, 'board'), (1, 'piece')] |
| stock fold | 0.298 | 0.104 | 0.022 | 0.264 | 0.44 / 0.32 | [0.005, 0.02, 0.322, 0.038, 0.061] | 1.00 | 0 / 7 | 66 | 31 | 0.0 | none / 0.27 / True | PASS |
| ready crane | 0.397 | 0.220 | 0.022 | 0.395 | 0.63 / 0.30 | [0.005, 0.198, 0.303, 0.068, 0.061] | 0.83 | 127 / 0 | 52 | 208 | 5.1 | ["(0, 'piece')", "(1, 'board')", "(1, 'tray')"] / 1.03 / False | FAIL: occluded 127 pts; limp(f=0.0) touches [(0, 'piece'), (1, 'board'), (1, 'tray')] |
| side tuck | 0.386 | 0.004 | -0.016 | 0.178 | 0.41 / 0.19 | [0.005, 0.075, 0.191, 0.083, 0.061] | 0.89 | 236 / 0 | 41 | 71 | 0.0 | none / 0.75 / True | FAIL: r0 underground: lowest point -16 mm; r1 underground: lowest point -16 mm |
| searched | 0.391 | 0.020 | 0.013 | 0.245 | 0.20 / 0.06 | [0.005, 0.058, 0.054, 0.034, 0.061] | 1.47 | 0 / 16 | 73 | 208 | 7.9 | none / 0.42 / False | PASS |

### ext:140,150, 57 mm squares, 25 mm border, gap 100 mm

| pose | height m | TCP z m | lowest m | radius m | holding tau sum / worst (x stall) | tau per joint pan,lift,elbow,wrist,roll (x stall) | trip s | occluded pts (hidden) / margin px | min clear mm | stand mm | spring N | limp: touches / travel rad / settled | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old tower | 0.682 | 0.674 | 0.022 | 0.492 | 0.81 / 0.51 | [0.005, 0.514, 0.196, 0.1, 0.061] | 1.59 | 0 / 11 | 63 | 228 | 14.5 | none / 1.79 / False | PASS |
| IK-agent pose | 0.613 | 0.516 | 0.022 | 0.292 | 0.48 / 0.30 | [0.005, 0.115, 0.305, 0.06, 0.061] | 0.83 | 27 / 4 | 29 | 194 | 0.0 | ["(0, 'board')", "(1, 'board')", "(1, 'piece')"] / 1.40 / False | FAIL: r0 clear 29 mm to board; r1 clear 29 mm to board |
| stock fold | 0.304 | 0.147 | 0.022 | 0.238 | 0.45 / 0.32 | [0.005, 0.02, 0.322, 0.05, 0.061] | 0.83 | 1201 / 0 | 42 | 123 | 0.0 | none / 0.45 / True | FAIL: occluded 1201 pts |
| ready crane | 0.397 | 0.220 | 0.022 | 0.395 | 0.63 / 0.30 | [0.005, 0.198, 0.303, 0.068, 0.061] | 0.83 | 276 / 0 | 42 | 228 | 5.1 | ["(0, 'piece')", "(1, 'board')", "(1, 'tray')"] / 1.03 / False | FAIL: occluded 276 pts; limp(f=0.0) touches [(0, 'piece'), (1, 'board'), (1, 'tray')] |
| side tuck | 0.386 | 0.004 | -0.016 | 0.178 | 0.41 / 0.19 | [0.005, 0.075, 0.191, 0.083, 0.061] | 0.89 | 607 / 0 | 33 | 97 | 0.0 | none / 0.75 / True | FAIL: r0 underground: lowest point -16 mm; r1 underground: lowest point -16 mm |
| searched | 0.373 | 0.037 | 0.014 | 0.316 | 0.21 / 0.06 | [0.005, 0.054, 0.063, 0.032, 0.061] | 1.62 | 0 / 11 | 63 | 228 | 13.0 | none / 0.64 / False | PASS |

### ext:140,150, 57 mm squares, 35 mm border, gap 100 mm

| pose | height m | TCP z m | lowest m | radius m | holding tau sum / worst (x stall) | tau per joint pan,lift,elbow,wrist,roll (x stall) | trip s | occluded pts (hidden) / margin px | min clear mm | stand mm | spring N | limp: touches / travel rad / settled | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old tower | 0.682 | 0.674 | 0.022 | 0.492 | 0.81 / 0.51 | [0.005, 0.514, 0.196, 0.1, 0.061] | 1.59 | 0 / 7 | 53 | 234 | 14.5 | none / 1.79 / False | PASS |
| IK-agent pose | 0.613 | 0.516 | 0.022 | 0.292 | 0.48 / 0.30 | [0.005, 0.115, 0.305, 0.06, 0.061] | 0.83 | 43 / 0 | 20 | 198 | 0.0 | ["(0, 'board')", "(1, 'board')", "(1, 'piece')"] / 1.40 / False | FAIL: r0 clear 20 mm to board; r1 clear 20 mm to board |
| stock fold | 0.304 | 0.147 | 0.022 | 0.238 | 0.45 / 0.32 | [0.005, 0.02, 0.322, 0.05, 0.061] | 0.83 | 1363 / 0 | 33 | 131 | 0.0 | none / 0.45 / True | FAIL: occluded 1363 pts; limp(f=0.0) clear 7 mm |
| ready crane | 0.397 | 0.220 | 0.022 | 0.395 | 0.63 / 0.30 | [0.005, 0.198, 0.303, 0.068, 0.061] | 0.83 | 411 / 0 | 33 | 234 | 5.1 | ["(0, 'piece')", "(1, 'board')"] / 1.01 / False | FAIL: occluded 411 pts; limp(f=0.0) touches [(0, 'piece'), (1, 'board')] |
| side tuck | 0.386 | 0.004 | -0.016 | 0.178 | 0.41 / 0.19 | [0.005, 0.075, 0.191, 0.083, 0.061] | 1.00 | 649 / 0 | 46 | 82 | 0.0 | none / 0.75 / True | FAIL: r0 underground: lowest point -16 mm; r1 underground: lowest point -16 mm |
| searched | 0.373 | 0.037 | 0.014 | 0.316 | 0.21 / 0.06 | [0.005, 0.054, 0.063, 0.032, 0.061] | 1.62 | 0 / 7 | 53 | 234 | 13.0 | none / 0.64 / False | PASS |

### ext:140,150, 57 mm squares, 51 mm border, gap 113 mm

| pose | height m | TCP z m | lowest m | radius m | holding tau sum / worst (x stall) | tau per joint pan,lift,elbow,wrist,roll (x stall) | trip s | occluded pts (hidden) / margin px | min clear mm | stand mm | spring N | limp: touches / travel rad / settled | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old tower | 0.682 | 0.674 | 0.022 | 0.492 | 0.81 / 0.51 | [0.012, 0.511, 0.256, 0.032, 0.066] | 1.62 | 0 / 31 | 50 | 230 | 14.5 | none / 1.79 / False | PASS |
| IK-agent pose | 0.613 | 0.516 | 0.022 | 0.426 | 0.44 / 0.23 | [0.012, 0.184, 0.226, 0.096, 0.066] | 0.90 | 53 / 5 | 18 | 182 | 5.1 | ["(0, 'robot1')", "(1, 'board')", "(1, 'robot0')"] / 1.33 / False | FAIL: r0 clear 18 mm to board; r1 clear 18 mm to board |
| stock fold | 0.304 | 0.147 | 0.022 | 0.238 | 0.44 / 0.26 | [0.012, 0.024, 0.261, 0.083, 0.066] | 0.82 | 1117 / 0 | 30 | 156 | 0.0 | none / 0.45 / True | FAIL: occluded 1117 pts; limp(f=0.0) clear 4 mm |
| ready crane | 0.397 | 0.220 | 0.022 | 0.395 | 0.57 / 0.24 | [0.012, 0.201, 0.243, 0.065, 0.066] | 0.82 | 345 / 0 | 30 | 230 | 5.1 | ["(0, 'board')", "(1, 'board')"] / 0.91 / False | FAIL: occluded 345 pts; limp(f=0.0) touches [(0, 'board'), (1, 'board')] |
| side tuck | 0.386 | 0.004 | -0.016 | 0.178 | 0.32 / 0.13 | [0.012, 0.078, 0.13, 0.049, 0.066] | 1.00 | 543 / 0 | 43 | 101 | 0.0 | none / 0.75 / True | FAIL: r0 underground: lowest point -16 mm; r1 underground: lowest point -16 mm |
| searched | 0.392 | 0.021 | 0.013 | 0.245 | 0.25 / 0.10 | [0.012, 0.061, 0.013, 0.098, 0.066] | 1.22 | 0 / 8 | 50 | 230 | 7.9 | none / 0.40 / False | PASS |

Cool-down pose, 57 mm squares / 51 mm border: robot 0 [-1.396, -0.995, 1.376, 0.782], robot 1 [-1.396, -0.995, 1.376, 0.782]; height 0.297 m; servo-ON holding torque per joint (x stall) [[0.012, 0.048, 0.232, 0.077, 0.066], [0.005, 0.041, 0.238, 0.013, 0.003]] (servos OFF there: no heat); power-off travel 0.10 rad, touches none, min clearance 24 mm; trip to ready 0.89 s
