"""
Accelerometer Sensor Simulation

Simulates a 2D spacecraft accelerometer.
Uses the shared SensorNoise model.
"""

import math

from dataclasses import dataclass

from sensors.noise import NoiseConfig, SensorNoise


@dataclass
class AccelerometerReading:

    specific_force_x: float
    specific_force_y: float

    unit: str = "m/s^2"


class Accelerometer:

    def __init__(
        self,
        noise_std: float = 0.0,
        bias_x: float = 0.0,
        bias_y: float = 0.0,
        seed: int = None
    ):

        self.noise_x = SensorNoise(
            config=NoiseConfig(
                noise_std=noise_std,
                bias=bias_x
            ),
            seed=seed
        )

        self.noise_y = SensorNoise(
            config=NoiseConfig(
                noise_std=noise_std,
                bias=bias_y
            ),
            seed=None if seed is None else seed + 1
        )

    @staticmethod
    def calculate_specific_force(
        ax: float,
        ay: float,
        gravity: float
    ):

        fx = ax
        fy = ay + gravity

        return fx, fy

    @staticmethod
    def world_to_body(
        fx: float,
        fy: float,
        theta: float
    ):

        cos_theta = math.cos(theta)
        sin_theta = math.sin(theta)

        body_fx = (
            fx * cos_theta
            + fy * sin_theta
        )

        body_fy = (
            -fx * sin_theta
            + fy * cos_theta
        )

        return body_fx, body_fy

    def measure(
        self,
        ax: float,
        ay: float,
        theta: float,
        gravity: float
    ):

        # Step 1: Calculate world-frame specific force

        fx, fy = self.calculate_specific_force(
            ax,
            ay,
            gravity
        )

        # Step 2: Transform into spacecraft body frame

        body_fx, body_fy = self.world_to_body(
            fx,
            fy,
            theta
        )

        # Step 3: Apply independent noise and bias

        measured_x = self.noise_x.apply(body_fx)
        measured_y = self.noise_y.apply(body_fy)

        # Step 4: Return sensor reading

        return AccelerometerReading(
            specific_force_x=measured_x,
            specific_force_y=measured_y
        )