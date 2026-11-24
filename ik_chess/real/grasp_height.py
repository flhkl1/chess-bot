"""Real-runner entry to the ONE grasp-height chooser, which lives in core (`ik_chess.grasp_height`). Kept so existing imports (`real.grasp_height`) work; the real measured profiles use the team convention (the default)."""
from ik_chess.grasp_height import *  # noqa: F401,F403
from ik_chess.grasp_height import MAX_Z_FRAC, PREFER_HIGH, SECANT_MM, choose_all, choose_height, contact_max_slope, overlap_slope, profile_samples, segment_slopes, slope_deg  # noqa: F401
