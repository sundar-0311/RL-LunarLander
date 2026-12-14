import math

from dataclasses import dataclass

from sensors.sensor_suite import (
    SensorSuite,
    SensorSuiteReadings
)

from estimation.combined_kalman_estimator import (
    CombinedKalmanEstimator
)

from estimation.estimated_state import EstimatedState


@dataclass
class SensorEstimatorResult:

    sensor_readings: SensorSuiteReadings
    estimated_state: EstimatedState


class SensorEstimator:

    def __init__(
        self,
        sensor_suite=None,
        initial_state=None
    ):

        # Initialize sensor suite
        self.sensor_suite = sensor_suite or SensorSuite()

        # Create an independent initial estimated state
        if initial_state is None:
            initial_state = EstimatedState()

        self.initial_state = EstimatedState(
            x=initial_state.x,
            y=initial_state.y,
            vx=initial_state.vx,
            vy=initial_state.vy,
            theta=initial_state.theta,
            omega=initial_state.omega,
            time=initial_state.time
        )

        # Initialize combined Kalman estimator
        self.estimator = CombinedKalmanEstimator(
            initial_state=self.initial_state
        )

        # Store latest estimated state independently
        self.estimated_state = EstimatedState(
            x=self.initial_state.x,
            y=self.initial_state.y,
            vx=self.initial_state.vx,
            vy=self.initial_state.vy,
            theta=self.initial_state.theta,
            omega=self.initial_state.omega,
            time=self.initial_state.time
        )

    @staticmethod
    def body_to_world(
        specific_force_x,
        specific_force_y,
        theta
    ):

        cos_theta = math.cos(theta)
        sin_theta = math.sin(theta)

        world_fx = (
            specific_force_x * cos_theta
            - specific_force_y * sin_theta
        )

        world_fy = (
            specific_force_x * sin_theta
            + specific_force_y * cos_theta
        )

        return world_fx, world_fy

    def update(
        self,
        spacecraft_state,
        ax,
        ay,
        dt,
        gravity,
        ground_y=0.0
    ):

        inputs = [
            ax,
            ay,
            dt,
            gravity,
            ground_y
        ]

        if not all(math.isfinite(value) for value in inputs):
            raise ValueError(
                "All inputs must be finite."
            )

        if dt <= 0:
            raise ValueError(
                "Time step must be positive."
            )

        if gravity <= 0:
            raise ValueError(
                "Gravity must be positive."
            )

        # ----------------------------------
        # STEP 1: SENSOR MEASUREMENTS
        # ----------------------------------

        readings = self.sensor_suite.measure(
            spacecraft_state=spacecraft_state,
            ax=ax,
            ay=ay,
            gravity=gravity,
            ground_y=ground_y
        )

        # ----------------------------------
        # STEP 2: GET ESTIMATED ANGLE
        # ----------------------------------

        estimated_theta = self.estimated_state.theta

        # ----------------------------------
        # STEP 3: BODY TO WORLD CONVERSION
        # ----------------------------------

        world_fx, world_fy = self.body_to_world(
            specific_force_x=(
                readings.acceleration.specific_force_x
            ),

            specific_force_y=(
                readings.acceleration.specific_force_y
            ),

            theta=estimated_theta
        )

        # ----------------------------------
        # STEP 4: GRAVITY COMPENSATION
        # ----------------------------------

        horizontal_acceleration = world_fx

        vertical_acceleration = world_fy - gravity

        # ----------------------------------
        # STEP 5: UPDATE KALMAN ESTIMATOR
        # ----------------------------------

        self.estimated_state = self.estimator.update(

            altitude_reading=(
                readings.altitude.measured_altitude
            ),

            horizontal_velocity_reading=(
                readings.horizontal_velocity.measured_velocity
            ),

            vertical_velocity_reading=(
                readings.vertical_velocity.measured_velocity
            ),

            gyroscope_reading=(
                readings.angular_velocity.measured_angular_velocity
            ),

            horizontal_acceleration=horizontal_acceleration,

            vertical_acceleration=vertical_acceleration,

            dt=dt,

            ground_y=ground_y
        )

        # ----------------------------------
        # STEP 6: RETURN RESULT
        # ----------------------------------

        return SensorEstimatorResult(
            sensor_readings=readings,
            estimated_state=self.estimated_state
        )