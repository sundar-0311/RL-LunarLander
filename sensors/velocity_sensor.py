"""
Velocity Sensor Simulation

Measures spacecraft horizontal and vertical velocity.
Uses the shared SensorNoise model.
"""

from dataclasses import dataclass

from sensors.noise import NoiseConfig, SensorNoise


@dataclass
class VelocityReading:
    measured_velocity: float
    axis: str
    unit: str = "m/s"


class VelocitySensor:

    def __init__(
        self,
        noise_std: float = 0.0,
        seed: int = None
    ):

        self.noise = SensorNoise(
            config=NoiseConfig(noise_std=noise_std),
            seed=seed
        )

    def measure_vertical(self, state):

        actual_velocity = state.vy

        measured_velocity = self.noise.apply(
            actual_velocity
        )

        return VelocityReading(
            measured_velocity=measured_velocity,
            axis="vertical"
        )

    def measure_horizontal(self, state):

        actual_velocity = state.vx

        measured_velocity = self.noise.apply(
            actual_velocity
        )

        return VelocityReading(
            measured_velocity=measured_velocity,
            axis="horizontal"
        )