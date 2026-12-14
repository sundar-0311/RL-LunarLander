"""Shared start-condition sampler: PID baseline and the RL environment use the same one."""
import numpy as np

# (low, high) per key; altitude is metres above the ground under the lander.
INITIAL_RANGES = {
    "x": (-30.0, 30.0),
    "altitude": (50.0, 100.0),
    "vx": (-2.0, 2.0),
    "vy": (-4.0, 0.0),
    "theta": (-0.10, 0.10),
    "omega": (-0.02, 0.02),
}


def sample_initial_condition(rng):
    """Random start for one episode. rng: numpy Generator."""
    return {k: float(rng.uniform(lo, hi)) for k, (lo, hi) in INITIAL_RANGES.items()}
