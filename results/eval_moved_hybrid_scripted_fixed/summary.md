# Moved-board eval: hybrid, skill=scripted, pose from fixed

schedule easy_v1.json, first 20 moves per pose

| Board offset (dx mm, dy mm, yaw deg) | Success | Lenient |
|---|---|---|
| +0, +0, +0 | 80% | 100% |
| +20, +0, +0 | 0% | 0% |
| -20, +0, +0 | 0% | 0% |
| +0, +20, +0 | 0% | 0% |
| +0, +40, +0 | 0% | 0% |
| +20, +20, +0 | 0% | 0% |
| +0, +0, +10 | 0% | 0% |
| +0, +0, -10 | 0% | 5% |
| +0, +0, +20 | 0% | 0% |
| -20, +20, -15 | 0% | 0% |

All poses: 8% (200 trials); moved poses only: 0%
