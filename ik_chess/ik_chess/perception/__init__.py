"""Probe perception (issues #21, #35): geometry of what the fixed cameras and the wrist camera can see, and the probe planner.

Fusion of per-square reads is NOT here: it has one implementation, percep-model's `read_views` (fitted on real multi-view data).
This package supplies what that fusion needs as inputs (per-square view weights from occlusion/quality) and everything about
WHERE to look next (visibility prediction, wrist viewpoint library, probe planning). No chess legality or game-state priors anywhere."""
