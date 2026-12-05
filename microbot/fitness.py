"""Fitness for the two tasks. The simulator and the real robot both use these."""

import numpy as np


def follow_fitness(distances, d0: float) -> float:
    """1 - mean(d_t) / d_0.

    distances are robot-to-target distances sampled through the episode, d0 the
    distance at the start. Standing still scores 0, closing on the target
    quickly scores near 1, driving away goes negative.
    """
    if len(distances) == 0 or d0 <= 0:
        return 0.0
    return float(1.0 - np.mean(distances) / d0)


def locomotion_fitness(start_xy, end_xy) -> float:
    """Straight-line distance covered, in meters."""
    return float(np.hypot(end_xy[0] - start_xy[0], end_xy[1] - start_xy[1]))
