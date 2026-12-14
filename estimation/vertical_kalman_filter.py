import numpy as np
from dataclasses import dataclass


@dataclass
class VerticalEstimate:
    y: float
    vy: float


class VerticalKalmanFilter:

    def __init__(
        self,
        initial_y=0.0,
        initial_vy=0.0,
        initial_position_variance=1.0,
        initial_velocity_variance=1.0,
        altimeter_std=0.5,
        velocity_std=0.2,
        acceleration_std=0.1
    ):

        values = [
            initial_y,
            initial_vy,
            initial_position_variance,
            initial_velocity_variance,
            altimeter_std,
            velocity_std,
            acceleration_std
        ]

        if not all(np.isfinite(value) for value in values):
            raise ValueError("All parameters must be finite.")

        if initial_position_variance <= 0:
            raise ValueError("Initial position variance must be positive.")

        if initial_velocity_variance <= 0:
            raise ValueError("Initial velocity variance must be positive.")

        if altimeter_std <= 0:
            raise ValueError("Altimeter standard deviation must be positive.")

        if velocity_std <= 0:
            raise ValueError("Velocity standard deviation must be positive.")

        if acceleration_std < 0:
            raise ValueError("Acceleration standard deviation cannot be negative.")

        # State vector: [altitude, vertical velocity]
        self.x = np.array([
            [initial_y],
            [initial_vy]
        ], dtype=float)

        # Initial estimation uncertainty
        self.P = np.array([
            [initial_position_variance, 0.0],
            [0.0, initial_velocity_variance]
        ], dtype=float)

        # Measurement uncertainty
        self.R = np.diag([
            altimeter_std ** 2,
            velocity_std ** 2
        ])

        # Acceleration uncertainty
        self.acceleration_variance = acceleration_std ** 2

        # Both altitude and vertical velocity are measured directly
        self.H = np.eye(2)

    def update(
        self,
        altitude_reading,
        vertical_velocity_reading,
        vertical_acceleration,
        dt,
        ground_y=0.0
    ):

        inputs = [
            altitude_reading,
            vertical_velocity_reading,
            vertical_acceleration,
            dt,
            ground_y
        ]

        if not all(np.isfinite(value) for value in inputs):
            raise ValueError("All inputs must be finite.")

        if dt <= 0:
            raise ValueError("Time step must be positive.")

        if altitude_reading < 0:
            raise ValueError("Altitude cannot be negative.")

        # Convert ground-relative altitude into world coordinates
        measured_y = altitude_reading + ground_y

        # ----------------------------------
        # STEP 1: PREDICTION
        # ----------------------------------

        F = np.array([
            [1.0, dt],
            [0.0, 1.0]
        ])

        B = np.array([
            [0.5 * dt ** 2],
            [dt]
        ])

        acceleration = np.array([
            [vertical_acceleration]
        ])

        # Predict position and velocity
        x_pred = F @ self.x + B @ acceleration

        # Process noise caused by acceleration uncertainty
        Q = (
            B @ B.T
        ) * self.acceleration_variance

        # Predict uncertainty
        P_pred = F @ self.P @ F.T + Q

        # ----------------------------------
        # STEP 2: MEASUREMENT CORRECTION
        # ----------------------------------

        Z = np.array([
            [measured_y],
            [vertical_velocity_reading]
        ])

        innovation = Z - self.H @ x_pred

        innovation_covariance = (
            self.H @ P_pred @ self.H.T + self.R
        )

        K = (
            P_pred @ self.H.T
            @ np.linalg.inv(innovation_covariance)
        )

        # Correct estimated state
        self.x = x_pred + K @ innovation

        # Joseph form covariance update
        I = np.eye(2)

        A = I - K @ self.H

        self.P = (
            A @ P_pred @ A.T
            + K @ self.R @ K.T
        )

        return VerticalEstimate(
            y=float(self.x[0, 0]),
            vy=float(self.x[1, 0])
        )