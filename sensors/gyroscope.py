"""
Gyroscope Sensor Simulation

Measures spacecraft angular velocity.
Uses the shared SensorNoise model.
"""

from dataclasses import dataclass

from sensors.noise import NoiseConfig, SensorNoise


@dataclass
class GyroscopeReading:
    measured_angular_velocity: float
    unit: str = "rad/s"


class Gyroscope:

    def __init__(
        self,
        noise_std: float = 0.0,
        bias: float = 0.0,
        seed: int = None
    ):
        self.noise_std = noise_std
        self.bias = bias
        self.noise = SensorNoise(
            config=NoiseConfig(
                noise_std=noise_std,
                bias=bias
            ),
            seed=seed
        )

    def measure(self, state):

        actual_omega = state.omega

        measured_omega = self.noise.apply(
            actual_omega
        )

        return GyroscopeReading(
            measured_angular_velocity=measured_omega
        )