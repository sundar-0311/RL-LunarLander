"""
Estimated Spacecraft State

Stores the estimated physical state of the spacecraft.

This is separate from SpacecraftState, which stores
the actual state maintained by the physics engine.

Coordinate conventions:
    +X = Right
    +Y = Up
    +Theta = Clockwise

Angular measurements use radians.
"""

from dataclasses import dataclass
from math import isfinite


@dataclass
class EstimatedState:

    # Translational position
    x: float = 0.0
    y: float = 0.0

    # Translational velocity
    vx: float = 0.0
    vy: float = 0.0

    # Rotational state
    theta: float = 0.0
    omega: float = 0.0

    # Estimation timestamp
    time: float = 0.0

    # ========================================
    # VALIDATION
    # ========================================

    def __post_init__(self):

        values = {
            "x": self.x,
            "y": self.y,
            "vx": self.vx,
            "vy": self.vy,
            "theta": self.theta,
            "omega": self.omega,
            "time": self.time
        }

        for name, value in values.items():

            if not isfinite(value):

                raise ValueError(
                    f"Estimated {name} must be a finite number."
                )

        if self.time < 0:

            raise ValueError(
                "Estimated time cannot be negative."
            )