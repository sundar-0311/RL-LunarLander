"""
Complementary Filter for Spacecraft State Estimation.

Combines:
1. Accelerometer-based velocity prediction.
2. Direct velocity sensor measurements.

Accelerometer readings are converted from body coordinates
to world coordinates before integration.

Coordinate convention:
    +X = Right
    +Y = Up
    +Theta = Clockwise
"""

import math

from estimation.estimated_state import EstimatedState


class ComplementaryFilter:

    def __init__(
        self,
        alpha=0.98,
        initial_state=None
    ):

        if not 0.0 <= alpha <= 1.0:
            raise ValueError("Alpha must be between 0 and 1.")

        self.alpha = alpha

        if initial_state is None:
            self.estimated_state = EstimatedState()

        else:
            self.estimated_state = EstimatedState(
                x=initial_state.x,
                y=initial_state.y,
                vx=initial_state.vx,
                vy=initial_state.vy,
                theta=initial_state.theta,
                omega=initial_state.omega,
                time=initial_state.time
            )

    # ========================================
    # BODY FRAME TO WORLD FRAME
    # ========================================

    @staticmethod
    def body_to_world(fx, fy, theta):

        cos_theta = math.cos(theta)
        sin_theta = math.sin(theta)

        world_fx = (
            fx * cos_theta
            - fy * sin_theta
        )

        world_fy = (
            fx * sin_theta
            + fy * cos_theta
        )

        return world_fx, world_fy

    # ========================================
    # UPDATE ESTIMATED STATE
    # ========================================

    def update(
        self,
        altimeter_reading,
        horizontal_velocity_reading,
        vertical_velocity_reading,
        accelerometer_reading,
        gyroscope_reading,
        dt,
        gravity=1.62,
        ground_y=0.0
    ):

        # Validate inputs

        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("Timestep must be positive and finite.")

        if not math.isfinite(gravity) or gravity <= 0:
            raise ValueError("Gravity must be positive and finite.")

        if not math.isfinite(ground_y):
            raise ValueError("Ground height must be finite.")

        measurements = [
            altimeter_reading.measured_altitude,
            horizontal_velocity_reading.measured_velocity,
            vertical_velocity_reading.measured_velocity,
            accelerometer_reading.specific_force_x,
            accelerometer_reading.specific_force_y,
            gyroscope_reading.measured_angular_velocity
        ]

        if not all(math.isfinite(value) for value in measurements):
            raise ValueError("Sensor measurements must be finite.")

        altitude = altimeter_reading.measured_altitude

        if altitude < 0:
            raise ValueError("Measured altitude cannot be negative.")

        # ====================================
        # STEP 1: READ CURRENT ORIENTATION
        # ====================================

        theta = self.estimated_state.theta

        # ====================================
        # STEP 2: TRANSFORM ACCELERATION
        # ====================================

        world_fx, world_fy = self.body_to_world(
            accelerometer_reading.specific_force_x,
            accelerometer_reading.specific_force_y,
            theta
        )

        # Recover world-frame acceleration

        ax = world_fx
        ay = world_fy - gravity

        # ====================================
        # STEP 3: PREDICT VELOCITY
        # ====================================

        predicted_vx = (
            self.estimated_state.vx + ax * dt
        )

        predicted_vy = (
            self.estimated_state.vy + ay * dt
        )

        # ====================================
        # STEP 4: CORRECT USING VELOCITY SENSOR
        # ====================================

        measured_vx = horizontal_velocity_reading.measured_velocity

        measured_vy = vertical_velocity_reading.measured_velocity

        estimated_vx = (
            self.alpha * predicted_vx
            + (1.0 - self.alpha) * measured_vx
        )

        estimated_vy = (
            self.alpha * predicted_vy
            + (1.0 - self.alpha) * measured_vy
        )

        # ====================================
        # STEP 5: ESTIMATE POSITION
        # ====================================

        new_x = (
            self.estimated_state.x
            + estimated_vx * dt
        )

        new_y = altitude + ground_y

        # ====================================
        # STEP 6: UPDATE ORIENTATION
        # ====================================

        omega = gyroscope_reading.measured_angular_velocity

        new_theta = theta + omega * dt

        # ====================================
        # STEP 7: UPDATE TIME
        # ====================================

        new_time = self.estimated_state.time + dt

        # ====================================
        # STEP 8: STORE ESTIMATED STATE
        # ====================================

        self.estimated_state = EstimatedState(
            x=new_x,
            y=new_y,
            vx=estimated_vx,
            vy=estimated_vy,
            theta=new_theta,
            omega=omega,
            time=new_time
        )

        return self.estimated_state