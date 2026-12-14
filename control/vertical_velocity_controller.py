import math

from control.pid_controller import PIDController

from estimation.estimated_state import EstimatedState


class VerticalVelocityController:

    def __init__(
        self,
        kp,
        ki,
        kd,
        max_upward_acceleration=5.0,
        max_downward_acceleration=5.0
    ):

        if max_upward_acceleration <= 0:
            raise ValueError(
                "Maximum upward acceleration must be positive."
            )

        if max_downward_acceleration <= 0:
            raise ValueError(
                "Maximum downward acceleration must be positive."
            )

        self.max_upward_acceleration = max_upward_acceleration

        self.max_downward_acceleration = max_downward_acceleration

        self.pid = PIDController(
            kp=kp,
            ki=ki,
            kd=kd,
            output_limits=(
                -max_downward_acceleration,
                max_upward_acceleration
            )
        )

        self.target_velocity = None

        self.current_velocity = 0.0

        self.velocity_error = 0.0

        self.desired_acceleration = 0.0

    def update(
        self,
        target_velocity,
        estimated_state: EstimatedState,
        dt
    ):

        # ----------------------------------
        # STEP 1: INPUT VALIDATION
        # ----------------------------------

        if not math.isfinite(target_velocity):
            raise ValueError(
                "Target velocity must be finite."
            )

        if not math.isfinite(dt) or dt <= 0:
            raise ValueError(
                "Time step must be positive and finite."
            )

        if estimated_state is None:
            raise ValueError(
                "Estimated state cannot be None."
            )

        # ----------------------------------
        # STEP 2: READ ESTIMATED VELOCITY
        # ----------------------------------

        self.current_velocity = estimated_state.vy

        # ----------------------------------
        # STEP 3: STORE TARGET
        # ----------------------------------

        self.target_velocity = target_velocity

        # ----------------------------------
        # STEP 4: CALCULATE VELOCITY ERROR
        # ----------------------------------

        self.velocity_error = (
            target_velocity - self.current_velocity
        )

        # ----------------------------------
        # STEP 5: PID CONTROL
        # ----------------------------------

        self.desired_acceleration = self.pid.update(
            setpoint=target_velocity,
            measurement=self.current_velocity,
            dt=dt
        )

        # ----------------------------------
        # STEP 6: RETURN ACCELERATION COMMAND
        # ----------------------------------

        return self.desired_acceleration

    def reset(self):

        self.pid.reset()

        self.target_velocity = None

        self.current_velocity = 0.0

        self.velocity_error = 0.0

        self.desired_acceleration = 0.0