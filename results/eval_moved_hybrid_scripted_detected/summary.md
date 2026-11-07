# Moved-board eval: hybrid, skill=scripted, pose from detected

schedule easy_v1.json, first 20 moves per pose

| Board offset (dx mm, dy mm, yaw deg) | Success | Lenient |
|---|---|---|
| +0, +0, +0 | 80% | 100% |
| +20, +0, +0 | 75% | 95% |
| -20, +0, +0 | 90% | 100% |
| +0, +20, +0 | 80% | 100% |
| +0, +40, +0 | 65% | 95% |
| +20, +20, +0 | 90% | 95% |
| +0, +0, +10 | 85% | 100% |
| +0, +0, -10 | 70% | 90% |
| +0, +0, +20 | 90% | 100% |
| -20, +20, -15 | 65% | 90% |

All poses: 79% (200 trials); moved poses only: 79%
