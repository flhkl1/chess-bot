"""On-scene metrology (issue #90): the robot measures the board and the pieces in front of it from its own cameras.

Modules: lathe (silhouette model of a turned piece), segment (piece masks), pieces (joint silhouette fit, per type, plus the
naive single-view / two-view baselines), board (border, thickness, frame), profile (scene_profile.json, planner hook, placement advice).
Frame: millimetres, the robot frame of src/robot/board_geometry.py (z up, table z = 0). Images are assumed undistorted."""
