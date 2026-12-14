import math

from estimation.estimated_state import EstimatedState

from estimation.vertical_kalman_filter import (
    VerticalKalmanFilter
)

from estimation.horizontal_kalman_filter import (
    HorizontalKalmanFilter
)

from estimation.rotational_kalman_filter import (
    RotationalKalmanFilter
)


class CombinedKalmanEstimator:

    def __init__(
        self,
        initial_state=None
    ):

        if initial_state is None:
            initial_state = EstimatedState()

        # Validate initial state
        state_values = [
            initial_state.x,
            initial_state.y,
            initial_state.vx,
            initial_state.vy,
            initial_state.theta,
            initial_state.omega,
            initial_state.time
        ]

        if not all(math.isfinite(value) for value in state_values):
            raise ValueError(
                "Initial state must contain finite values."
            )

        # Estimated simulation time
        self.time = initial_state.time

        # ----------------------------------
        # VERTICAL FILTER
        # ----------------------------------

        self.vertical_filter = VerticalKalmanFilter(
            initial_y=initial_state.y,
            initial_vy=initial_state.vy
        )

        # ----------------------------------
        # HORIZONTAL FILTER
        # ----------------------------------

        self.horizontal_filter = HorizontalKalmanFilter(
            initial_x=initial_state.x,
            initial_vx=initial_state.vx
        )

        # ----------------------------------
        # ROTATIONAL FILTER
        # ----------------------------------

        self.rotational_filter = RotationalKalmanFilter(
            initial_theta=initial_state.theta,
            initial_omega=initial_state.omega
        )

    def update(
        self,
        altitude_reading,
        horizontal_velocity_reading,
        vertical_velocity_reading,
        gyroscope_reading,
        horizontal_acceleration,
        vertical_acceleration,
        dt,
        ground_y=0.0,
        horizontal_position_reading=None
    ):

        inputs = [
            altitude_reading,
            horizontal_velocity_reading,
            vertical_velocity_reading,
            gyroscope_reading,
            horizontal_acceleration,
            vertical_acceleration,
            dt,
            ground_y
        ]

        if horizontal_position_reading is not None:
            inputs.append(horizontal_position_reading)

        if not all(math.isfinite(value) for value in inputs):
            raise ValueError(
                "All inputs must be finite."
            )

        if dt <= 0:
            raise ValueError(
                "Time step must be positive."
            )

        # ----------------------------------
        # STEP 1: UPDATE VERTICAL FILTER
        # ----------------------------------

        vertical_estimate = self.vertical_filter.update(
            altitude_reading=altitude_reading,
            vertical_velocity_reading=vertical_velocity_reading,
            vertical_acceleration=vertical_acceleration,
            dt=dt,
            ground_y=ground_y
        )

        # ----------------------------------
        # STEP 2: UPDATE HORIZONTAL FILTER
        # ----------------------------------

        horizontal_estimate = self.horizontal_filter.update(
            horizontal_velocity_reading=horizontal_velocity_reading,
            horizontal_acceleration=horizontal_acceleration,
            dt=dt,
            position_reading=horizontal_position_reading
        )

        # ----------------------------------
        # STEP 3: UPDATE ROTATIONAL FILTER
        # ----------------------------------

        rotational_estimate = self.rotational_filter.update(
            gyroscope_reading=gyroscope_reading,
            dt=dt
        )

        # ----------------------------------
        # STEP 4: UPDATE TIME
        # ----------------------------------

        self.time += dt

        # ----------------------------------
        # STEP 5: COMBINE ESTIMATES
        # ----------------------------------

        return EstimatedState(
            x=horizontal_estimate.x,
            y=vertical_estimate.y,
            vx=horizontal_estimate.vx,
            vy=vertical_estimate.vy,
            theta=rotational_estimate.theta,
            omega=rotational_estimate.omega,
            time=self.time
        )