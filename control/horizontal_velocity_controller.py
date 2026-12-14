import math

from control.pid_controller import PIDController


class HorizontalVelocityController:

    def __init__(
        self,
        kp,
        ki,
        kd,
        max_acceleration=5.0,
        max_deceleration=5.0
    ):

        values = [
            max_acceleration,
            max_deceleration
        ]

        if not all(math.isfinite(value) for value in values):
            raise ValueError(
                "Acceleration limits must be finite."
            )

        if max_acceleration <= 0:
            raise ValueError(
                "Maximum acceleration must be positive."
            )

        if max_deceleration <= 0:
            raise ValueError(
                "Maximum deceleration must be positive."
            )

        self.max_acceleration = max_acceleration
        self.max_deceleration = max_deceleration

        self.pid = PIDController(
            kp=kp,
            ki=ki,
            kd=kd,
            output_limits=(
                -max_deceleration,
                max_acceleration
            )
        )

    # =====================================
    # HORIZONTAL VELOCITY CONTROL
    # =====================================

    def update(
        self,
        target_velocity,
        estimated_state,
        dt
    ):

        if not math.isfinite(target_velocity):
            raise ValueError(
                "Target velocity must be finite."
            )

        # Read estimated horizontal velocity.
        # Never use actual physics state here.

        current_velocity = estimated_state.vx

        # PID converts velocity error
        # into desired horizontal acceleration.

        desired_acceleration = self.pid.update(
            setpoint=target_velocity,
            measurement=current_velocity,
            dt=dt
        )

        return desired_acceleration

    # =====================================
    # RESET CONTROLLER
    # =====================================

    def reset(self):

        self.pid.reset()