"""
Altimeter Sensor Simulation

Measures spacecraft altitude relative to the lunar surface.
Uses the shared SensorNoise model.
"""

from dataclasses import dataclass

from sensors.noise import NoiseConfig, SensorNoise


@dataclass
class AltimeterReading:
    measured_altitude: float
    unit: str = "meters"


class Altimeter:

    def __init__(
        self,
        noise_std: float = 0.0,
        seed: int = None
    ):
        self.noise = SensorNoise(
            config=NoiseConfig(noise_std=noise_std),
            seed=seed
        )

    @staticmethod
    def calculate_altitude(
        spacecraft_y: float,
        ground_y: float = 0.0
    ) -> float:

        altitude = spacecraft_y - ground_y

        if altitude < 0:
            raise ValueError(
                "Spacecraft reference position is below ground."
            )

        return altitude

    def measure(
        self,
        spacecraft_y: float,
        ground_y: float = 0.0
    ) -> AltimeterReading:

        actual_altitude = self.calculate_altitude(
            spacecraft_y,
            ground_y
        )

        measured_altitude = self.noise.apply(
            actual_altitude
        )

        return AltimeterReading(
            measured_altitude=measured_altitude
        )