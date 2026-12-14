import math

from control.pid_controller import PIDController


class HorizontalPositionController:

    def __init__(
        self,
        kp,
        ki,
        kd,
        max_horizontal_velocity=20.0
    ):

        if not math.isfinite(max_horizontal_velocity):
            raise ValueError(
                "Maximum horizontal velocity must be finite."
            )

        if max_horizontal_velocity <= 0:
            raise ValueError(
                "Maximum horizontal velocity must be positive."
            )

        self.max_horizontal_velocity = max_horizontal_velocity

        self.pid = PIDController(
            kp=kp,
            ki=ki,
            kd=kd,
            output_limits=(
                -max_horizontal_velocity,
                max_horizontal_velocity
            )
        )

    # =====================================
    # HORIZONTAL POSITION CONTROL
    # =====================================

    def update(
        self,
        target_position,
        estimated_state,
        dt
    ):

        if not math.isfinite(target_position):
            raise ValueError(
                "Target position must be finite."
            )

        # Read estimated horizontal position.
        # Never use the actual physics state here.

        current_position = estimated_state.x

        # Calculate position error.

        error = target_position - current_position

        # PID converts position error into
        # desired horizontal velocity.

        desired_velocity = self.pid.update(
            setpoint=target_position,
            measurement=current_position,
            dt=dt
        )

        return desired_velocity

    # =====================================
    # RESET CONTROLLER
    # =====================================

    def reset(self):

        self.pid.reset()