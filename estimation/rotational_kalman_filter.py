import numpy as np
from dataclasses import dataclass


@dataclass
class RotationalEstimate:
    theta: float
    omega: float


class RotationalKalmanFilter:

    def __init__(
        self,
        initial_theta=0.0,
        initial_omega=0.0,
        initial_angle_variance=0.1,
        initial_angular_velocity_variance=0.1,
        gyroscope_std=0.01,
        angular_acceleration_std=0.1
    ):

        values = [
            initial_theta,
            initial_omega,
            initial_angle_variance,
            initial_angular_velocity_variance,
            gyroscope_std,
            angular_acceleration_std
        ]

        if not all(np.isfinite(value) for value in values):
            raise ValueError("All parameters must be finite.")

        if initial_angle_variance <= 0:
            raise ValueError("Initial angle variance must be positive.")

        if initial_angular_velocity_variance <= 0:
            raise ValueError(
                "Initial angular velocity variance must be positive."
            )

        if gyroscope_std <= 0:
            raise ValueError(
                "Gyroscope standard deviation must be positive."
            )

        if angular_acceleration_std < 0:
            raise ValueError(
                "Angular acceleration standard deviation cannot be negative."
            )

        # State vector: [theta, omega]
        self.x = np.array([
            [initial_theta],
            [initial_omega]
        ], dtype=float)

        # Initial covariance matrix
        self.P = np.array([
            [initial_angle_variance, 0.0],
            [0.0, initial_angular_velocity_variance]
        ], dtype=float)

        # Gyroscope measurement variance
        self.R = np.array([
            [gyroscope_std ** 2]
        ], dtype=float)

        # Uncertainty caused by unmodelled angular acceleration
        self.angular_acceleration_variance = (
            angular_acceleration_std ** 2
        )

    def update(
        self,
        gyroscope_reading,
        dt
    ):

        inputs = [
            gyroscope_reading,
            dt
        ]

        if not all(np.isfinite(value) for value in inputs):
            raise ValueError("All inputs must be finite.")

        if dt <= 0:
            raise ValueError("Time step must be positive.")

        # ----------------------------------
        # STEP 1: PREDICTION
        # ----------------------------------

        # State transition matrix
        F = np.array([
            [1.0, dt],
            [0.0, 1.0]
        ])

        # Angular acceleration noise mapping
        B = np.array([
            [0.5 * dt ** 2],
            [dt]
        ])

        # Constant angular velocity prediction
        x_pred = F @ self.x

        # Process noise covariance
        Q = (
            B @ B.T
        ) * self.angular_acceleration_variance

        # Predict covariance
        P_pred = F @ self.P @ F.T + Q

        # ----------------------------------
        # STEP 2: GYROSCOPE CORRECTION
        # ----------------------------------

        # Gyroscope measures angular velocity
        H = np.array([
            [0.0, 1.0]
        ])

        Z = np.array([
            [gyroscope_reading]
        ])

        # Measurement innovation
        innovation = Z - H @ x_pred

        # Innovation covariance
        innovation_covariance = (
            H @ P_pred @ H.T + self.R
        )

        # Kalman gain
        K = (
            P_pred @ H.T
            @ np.linalg.inv(innovation_covariance)
        )

        # Correct estimated state
        self.x = x_pred + K @ innovation

        # ----------------------------------
        # STEP 3: COVARIANCE UPDATE
        # ----------------------------------

        I = np.eye(2)

        A = I - K @ H

        # Joseph covariance update
        self.P = (
            A @ P_pred @ A.T
            + K @ self.R @ K.T
        )

        # ----------------------------------
        # STEP 4: RETURN ESTIMATE
        # ----------------------------------

        return RotationalEstimate(
            theta=float(self.x[0, 0]),
            omega=float(self.x[1, 0])
        )