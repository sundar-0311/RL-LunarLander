import math

from control.pid_controller import PIDController


class AttitudeController:
    """
    Cascaded PID attitude stabilization controller.

    Outer PID:
        Orientation error -> Desired angular velocity

    Inner PID:
        Angular velocity error -> Desired angular acceleration

    Project convention:
        Positive theta = clockwise
        Positive omega = clockwise
        Positive angular acceleration = clockwise
    """

    def __init__(
        self,
        angle_kp,
        angle_ki,
        angle_kd,
        rate_kp,
        rate_ki,
        rate_kd,
        max_angular_velocity=1.0,
        max_angular_acceleration=2.0
    ):

        if max_angular_velocity <= 0:
            raise ValueError(
                "Maximum angular velocity must be positive"
            )

        if max_angular_acceleration <= 0:
            raise ValueError(
                "Maximum angular acceleration must be positive"
            )

        self.max_angular_velocity = max_angular_velocity
        self.max_angular_acceleration = max_angular_acceleration

        # Outer loop: attitude controller
        self.angle_pid = PIDController(
            kp=angle_kp,
            ki=angle_ki,
            kd=angle_kd,
            output_limits=(
                -max_angular_velocity,
                max_angular_velocity
            )
        )

        # Inner loop: angular velocity controller
        self.rate_pid = PIDController(
            kp=rate_kp,
            ki=rate_ki,
            kd=rate_kd,
            output_limits=(
                -max_angular_acceleration,
                max_angular_acceleration
            )
        )

    def update(
        self,
        target_angle,
        estimated_state,
        dt
    ):
        """
        Calculates the desired angular acceleration.

        Parameters:
            target_angle:
                Desired spacecraft orientation in radians.

            estimated_state:
                Estimated spacecraft state containing
                theta and omega.

            dt:
                Simulation timestep.

        Returns:
            Desired angular acceleration (rad/s^2).
        """

        if not math.isfinite(target_angle):
            raise ValueError("Target angle must be finite")

        if not math.isfinite(dt) or dt <= 0:
            raise ValueError(
                "Timestep must be positive and finite"
            )

        # -------------------------------------------------
        # STEP 1: Calculate orientation error
        # -------------------------------------------------

        angle_error = target_angle - estimated_state.theta

        # Normalize angular error to [-pi, pi].
        # This ensures the spacecraft takes the shorter
        # rotational path toward its target.
        angle_error = math.atan2(
            math.sin(angle_error),
            math.cos(angle_error)
        )

        # -------------------------------------------------
        # STEP 2: Outer PID
        # -------------------------------------------------

        desired_angular_velocity = self.angle_pid.update(
            setpoint=angle_error,
            measurement=0.0,
            dt=dt
        )

        # -------------------------------------------------
        # STEP 3: Inner PID
        # -------------------------------------------------

        desired_angular_acceleration = self.rate_pid.update(
            setpoint=desired_angular_velocity,
            measurement=estimated_state.omega,
            dt=dt
        )

        # -------------------------------------------------
        # STEP 4: Return control command
        # -------------------------------------------------

        return desired_angular_acceleration

    def reset(self):
        """
        Resets both PID controllers.
        """

        self.angle_pid.reset()
        self.rate_pid.reset()