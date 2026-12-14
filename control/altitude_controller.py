from control.pid_controller import PIDController
from estimation.estimated_state import EstimatedState


class AltitudeController:

    def __init__(
        self,
        kp,
        ki,
        kd,
        max_climb_velocity=20.0,
        max_descent_velocity=20.0
    ):

        if max_climb_velocity <= 0:
            raise ValueError(
                "Maximum climb velocity must be positive."
            )

        if max_descent_velocity <= 0:
            raise ValueError(
                "Maximum descent velocity must be positive."
            )

        self.max_climb_velocity = max_climb_velocity
        self.max_descent_velocity = max_descent_velocity

        self.pid = PIDController(
            kp=kp,
            ki=ki,
            kd=kd,
            output_limits=(
                -max_descent_velocity,
                max_climb_velocity
            )
        )

        self.target_altitude = None

        self.current_altitude = 0.0
        self.altitude_error = 0.0
        self.desired_vertical_velocity = 0.0

    def update(
        self,
        target_altitude,
        estimated_state: EstimatedState,
        dt,
        ground_y=0.0
    ):

        if dt <= 0:
            raise ValueError("dt must be positive.")

        if target_altitude < 0:
            raise ValueError(
                "Target altitude cannot be negative."
            )

        if estimated_state is None:
            raise ValueError(
                "Estimated state cannot be None."
            )

        # STEP 1: Calculate estimated altitude

        self.current_altitude = (
            estimated_state.y - ground_y
        )

        if self.current_altitude < 0:
            raise ValueError(
                "Estimated spacecraft position is below ground."
            )

        # STEP 2: Store target altitude

        self.target_altitude = target_altitude

        # STEP 3: Calculate altitude error

        self.altitude_error = (
            target_altitude - self.current_altitude
        )

        # STEP 4: PID calculation

        self.desired_vertical_velocity = self.pid.update(
            setpoint=target_altitude,
            measurement=self.current_altitude,
            dt=dt
        )

        return self.desired_vertical_velocity

    def reset(self):

        self.pid.reset()

        self.target_altitude = None

        self.current_altitude = 0.0
        self.altitude_error = 0.0
        self.desired_vertical_velocity = 0.0