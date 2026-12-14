# ============================================
# UNIFIED SPACECRAFT STATE
# PHASE 6.6.1
# ============================================

from dataclasses import dataclass
from math import isfinite


@dataclass
class SpacecraftState:

    # Translational position
    x: float = 0.0
    y: float = 100.0

    # Translational velocity
    vx: float = 0.0
    vy: float = 0.0

    # Rotational state
    theta: float = 0.0
    omega: float = 0.0

    # Propellant
    fuel: float = 200.0

    # Simulation time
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
            "fuel": self.fuel,
            "time": self.time
        }

        for name, value in values.items():

            if not isfinite(value):
                raise ValueError(
                    f"{name} must be a finite number"
                )

        if self.fuel < 0:
            raise ValueError(
                "Fuel cannot be negative"
            )

        if self.time < 0:
            raise ValueError(
                "Simulation time cannot be negative"
            )

    # ========================================
    # STATE VALIDATION AGAINST CONFIGURATION
    # ========================================

    def validate(self, config):

        if self.fuel > config.initial_fuel:
            raise ValueError(
                "Remaining fuel cannot exceed initial fuel"
            )

    # ========================================
    # CURRENT MASS
    # ========================================

    def get_mass(self, config):

        return config.dry_mass + self.fuel