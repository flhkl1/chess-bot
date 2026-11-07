Kripner overhead camera, 44 episodes x 5 frames (raw fisheye 1280x720, arm and king in view).

## 1. Real frames

- confident detection: **69.5%** of 220 frames (episodes with >= 1 confident frame: 100.0%)
- within-episode stability (max corner distance from the episode's median detection, confident frames): median **3.87 px**, p90 215.92 px, max 531.3 px
- median time 6.65 s/frame

## 2. Fake board movement on real frames (shift up to 2.5 squares, yaw up to 30 deg)

Success = max corner error <= 0.1 square on the board plane.

| method | n | corner success | max-corner err px median | p90 | max-corner err squares median | square-centre err squares median | centres within 0.1 sq |
|---|---|---|---|---|---|---|---|
| assume board did not move | 132 | 0.0% | | | 3.280 | | |
| prior | 132 | 37.9% | 5.78 | 606.5 | 0.131 | 0.040 | 56.1% |
| global | 132 | 33.3% | 33.96 | 605.4 | 0.854 | 0.306 | 50.0% |

