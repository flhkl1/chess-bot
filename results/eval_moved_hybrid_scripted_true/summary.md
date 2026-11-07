# Moved-board eval: hybrid, skill=scripted, pose from true

schedule easy_v1.json, first 20 moves per pose

| Board offset (dx mm, dy mm, yaw deg) | Success | Lenient |
|---|---|---|
| +0, +0, +0 | 80% | 100% |
| +20, +0, +0 | 85% | 100% |
| -20, +0, +0 | 90% | 100% |
| +0, +20, +0 | 85% | 100% |
| +0, +40, +0 | 75% | 95% |
| +20, +20, +0 | 90% | 100% |
| +0, +0, +10 | 80% | 95% |
| +0, +0, -10 | 75% | 85% |
| +0, +0, +20 | 80% | 100% |
| -20, +20, -15 | 75% | 90% |

All poses: 82% (200 trials); moved poses only: 82%
