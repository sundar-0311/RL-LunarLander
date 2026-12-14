from dataclasses import dataclass
import math

from sensors.altimeter import Altimeter
from sensors.velocity_sensor import VelocitySensor
from sensors.accelerometer import Accelerometer
from sensors.gyroscope import Gyroscope


@dataclass
class SensorSuiteReadings:

    altitude: object
    horizontal_velocity: object
    vertical_velocity: object
    acceleration: object
    angular_velocity: object
    time: float


class SensorSuite:

    def __init__(
        self,
        altimeter=None,
        velocity_sensor=None,
        accelerometer=None,
        gyroscope=None
    ):

        # Use supplied sensors or create default sensors.
        self.altimeter = altimeter or Altimeter()

        self.velocity_sensor = (
            velocity_sensor or VelocitySensor()
        )

        self.accelerometer = (
            accelerometer or Accelerometer()
        )

        self.gyroscope = gyroscope or Gyroscope()

    def measure(
        self,
        spacecraft_state,
        ax,
        ay,
        gravity,
        ground_y=0.0
    ):

        inputs = [ax, ay, gravity, ground_y]

        if not all(math.isfinite(value) for value in inputs):
            raise ValueError("All acceleration and gravity inputs must be finite.")

        if gravity <= 0:
            raise ValueError("Gravity must be positive.")

        # ----------------------------------
        # 1. ALTIMETER
        # ----------------------------------

        altitude_reading = self.altimeter.measure(
            spacecraft_state.y,
            ground_y
        )

        # ----------------------------------
        # 2. VELOCITY SENSOR
        # ----------------------------------

        horizontal_velocity_reading = (
            self.velocity_sensor.measure_horizontal(
                spacecraft_state
            )
        )

        vertical_velocity_reading = (
            self.velocity_sensor.measure_vertical(
                spacecraft_state
            )
        )

        # ----------------------------------
        # 3. ACCELEROMETER
        # ----------------------------------

        acceleration_reading = self.accelerometer.measure(
            ax=ax,
            ay=ay,
            theta=spacecraft_state.theta,
            gravity=gravity
        )

        # ----------------------------------
        # 4. GYROSCOPE
        # ----------------------------------

        angular_velocity_reading = self.gyroscope.measure(
            spacecraft_state
        )

        # ----------------------------------
        # 5. COMBINE SENSOR READINGS
        # ----------------------------------

        return SensorSuiteReadings(
            altitude=altitude_reading,
            horizontal_velocity=horizontal_velocity_reading,
            vertical_velocity=vertical_velocity_reading,
            acceleration=acceleration_reading,
            angular_velocity=angular_velocity_reading,
            time=spacecraft_state.time
        )