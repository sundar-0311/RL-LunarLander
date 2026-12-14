"""
Reusable Sensor Noise Model

Provides:
- Gaussian noise generation
- Configurable standard deviation
- Constant sensor bias
- Reproducible random seeds
"""

import random

from dataclasses import dataclass


# =====================================================
# NOISE CONFIGURATION
# =====================================================

@dataclass
class NoiseConfig:

    noise_std: float = 0.0

    bias: float = 0.0

    def __post_init__(self):

        if self.noise_std < 0:

            raise ValueError(
                "Noise standard deviation cannot be negative."
            )


# =====================================================
# SENSOR NOISE MODEL
# =====================================================

class SensorNoise:

    def __init__(
        self,
        config: NoiseConfig = None,
        seed: int = None
    ):

        self.config = config or NoiseConfig()

        self.rng = random.Random(seed)


    # =================================================
    # GENERATE GAUSSIAN NOISE
    # =================================================

    def generate_noise(self):

        return self.rng.gauss(
            0.0,
            self.config.noise_std
        )


    # =================================================
    # APPLY BIAS AND NOISE
    # =================================================

    def apply(self, true_value: float):

        noise = self.generate_noise()

        measured_value = (
            true_value
            + self.config.bias
            + noise
        )

        return measured_value