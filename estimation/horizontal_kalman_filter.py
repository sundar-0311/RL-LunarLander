import numpy as np
from dataclasses import dataclass


@dataclass
class HorizontalEstimate:
    x: float
    vx: float


class HorizontalKalmanFilter:

    def __init__(
        self,
        initial_x=0.0,
        initial_vx=0.0,
        initial_position_variance=1.0,
        initial_velocity_variance=1.0,
        position_std=0.5,
        velocity_std=0.2,
        acceleration_std=0.1
    ):

        values = [
            initial_x,
            initial_vx,
            initial_position_variance,
            initial_velocity_variance,
            position_std,
            velocity_std,
            acceleration_std
        ]

        if not all(np.isfinite(value) for value in values):
            raise ValueError("All parameters must be finite.")

        if initial_position_variance <= 0:
            raise ValueError("Initial position variance must be positive.")

        if initial_velocity_variance <= 0:
            raise ValueError("Initial velocity variance must be positive.")

        if position_std <= 0:
            raise ValueError("Position standard deviation must be positive.")

        if velocity_std <= 0:
            raise ValueError("Velocity standard deviation must be positive.")

        if acceleration_std < 0:
            raise ValueError("Acceleration standard deviation cannot be negative.")

        # State vector: [horizontal position, horizontal velocity]
        self.x = np.array([
            [initial_x],
            [initial_vx]
        ], dtype=float)

        # Initial covariance matrix
        self.P = np.array([
            [initial_position_variance, 0.0],
            [0.0, initial_velocity_variance]
        ], dtype=float)

        # Measurement covariance
        self.R = np.diag([
            position_std ** 2,
            velocity_std ** 2
        ])

        # Acceleration uncertainty
        self.acceleration_variance = acceleration_std ** 2

        # Position and velocity are directly measured
        self.H = np.eye(2)

    def update(
        self,
        horizontal_velocity_reading,
        horizontal_acceleration,
        dt,
        position_reading=None
    ):

        inputs = [
            horizontal_velocity_reading,
            horizontal_acceleration,
            dt
        ]

        if position_reading is not None:
            inputs.append(position_reading)

        if not all(np.isfinite(value) for value in inputs):
            raise ValueError("All inputs must be finite.")

        if dt <= 0:
            raise ValueError("Time step must be positive.")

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
            [horizontal_acceleration]
        ])

        # Predict position and velocity
        x_pred = F @ self.x + B @ acceleration

        # Process noise
        Q = (
            B @ B.T
        ) * self.acceleration_variance

        # Predict covariance
        P_pred = F @ self.P @ F.T + Q

        # ----------------------------------
        # STEP 2: MEASUREMENT CORRECTION
        # ----------------------------------

        # If no position sensor exists, use only velocity measurement.
        if position_reading is None:

            H = np.array([
                [0.0, 1.0]
            ])

            R = np.array([
                [self.R[1, 1]]
            ])

            Z = np.array([
                [horizontal_velocity_reading]
            ])

        else:

            H = self.H
            R = self.R

            Z = np.array([
                [position_reading],
                [horizontal_velocity_reading]
            ])

        innovation = Z - H @ x_pred

        innovation_covariance = (
            H @ P_pred @ H.T + R
        )

        K = (
            P_pred @ H.T
            @ np.linalg.inv(innovation_covariance)
        )

        # Correct estimated state
        self.x = x_pred + K @ innovation

        # Joseph covariance update
        I = np.eye(2)

        A = I - K @ H

        self.P = (
            A @ P_pred @ A.T
            + K @ R @ K.T
        )

        return HorizontalEstimate(
            x=float(self.x[0, 0]),
            vx=float(self.x[1, 0])
        )