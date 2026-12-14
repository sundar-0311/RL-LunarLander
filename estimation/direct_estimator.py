"""
Direct State Estimator

Combines sensor measurements to estimate
the spacecraft's physical state.

The estimator never accesses the actual
SpacecraftState maintained by the physics engine.

Position and orientation are estimated using
numerical integration.

Coordinate convention:
    +X = Right
    +Y = Up
    +Theta = Clockwise
"""

from math import isfinite

from estimation.estimated_state import EstimatedState


class DirectEstimator:

    def __init__(
        self,
        initial_state=None
    ):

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
    # UPDATE ESTIMATED STATE
    # ========================================

    def update(
        self,
        altimeter_reading,
        horizontal_velocity_reading,
        vertical_velocity_reading,
        gyroscope_reading,
        dt,
        ground_y=0.0
    ):

        # Validate timestep

        if not isfinite(dt) or dt <= 0:
            raise ValueError(
                "Timestep must be finite and positive."
            )

        if not isfinite(ground_y):
            raise ValueError(
                "Ground height must be finite."
            )

        # Step 1: Read sensor measurements

        altitude = altimeter_reading.measured_altitude

        vx = horizontal_velocity_reading.measured_velocity

        vy = vertical_velocity_reading.measured_velocity

        omega = gyroscope_reading.measured_angular_velocity

        # Step 2: Validate measurements

        measurements = {
            "altitude": altitude,
            "horizontal velocity": vx,
            "vertical velocity": vy,
            "angular velocity": omega
        }

        for name, value in measurements.items():

            if not isfinite(value):
                raise ValueError(
                    f"Invalid {name} measurement."
                )

        # Step 3: Estimate horizontal position

        new_x = (
            self.estimated_state.x
            + vx * dt
        )

        # Step 4: Estimate vertical position
        # Altimeter provides ground-relative altitude.

        new_y = altitude + ground_y

        # Step 5: Estimate spacecraft orientation

        new_theta = (
            self.estimated_state.theta
            + omega * dt
        )

        # Step 6: Update estimated time

        new_time = (
            self.estimated_state.time + dt
        )

        # Step 7: Construct new estimated state

        self.estimated_state = EstimatedState(
            x=new_x,
            y=new_y,
            vx=vx,
            vy=vy,
            theta=new_theta,
            omega=omega,
            time=new_time
        )

        return self.estimated_state