# Moved-board test in simulation

40 trials; board shifted uniformly within +/-40 mm in x and y and rotated within +/-15 deg; one random king move per trial; scripted IK expert; graded by Kripner's ground-truth checker. 22 sampled poses were redrawn because the board would overlap the robot's shoulder (physically impossible).

| Aim from | Move success |
|---|---|
| Fixed (nominal) board pose | 0% |
| Board detected from the overhead camera | 80% |
| True board pose (upper bound) | 78% |

Detector centre error: median 0.7 mm, max 0.8 mm (40/40 boards found).
