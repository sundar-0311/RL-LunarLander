import math


class DesiredAttitudeController:
    """
    Calculates desired spacecraft orientation from
    the required absolute thrust direction.

    Coordinate convention:
        Positive theta = clockwise
        Positive gimbal = clockwise
    """

    def __init__(self, max_tilt_angle):

        if not math.isfinite(max_tilt_angle):
            raise ValueError("Maximum tilt angle must be finite.")

        if max_tilt_angle <= 0:
            raise ValueError("Maximum tilt angle must be positive.")

        if max_tilt_angle > math.pi / 2:
            raise ValueError("Maximum tilt cannot exceed 90 degrees.")

        self.max_tilt_angle = max_tilt_angle
        self.last_result = None

    def update(self, desired_thrust_angle, estimated_state):

        if not math.isfinite(desired_thrust_angle):
            raise ValueError("Desired thrust angle must be finite.")

        if not math.isfinite(estimated_state.theta):
            raise ValueError("Estimated orientation must be finite.")

        # Normalize desired thrust angle.
        normalized_angle = math.atan2(
            math.sin(desired_thrust_angle),
            math.cos(desired_thrust_angle)
        )

        # Apply spacecraft tilt limits.
        desired_attitude = max(
            -self.max_tilt_angle,
            min(self.max_tilt_angle, normalized_angle)
        )

        # Remaining angle is handled by engine gimbal.
        required_gimbal_angle = (
            normalized_angle - desired_attitude
        )

        result = {
            "desired_thrust_angle": normalized_angle,
            "desired_attitude": desired_attitude,
            "required_gimbal_angle": required_gimbal_angle,
            "attitude_saturated": not math.isclose(
                normalized_angle,
                desired_attitude,
                abs_tol=1e-9
            ),
            "current_attitude": estimated_state.theta,
            "attitude_error": (
                desired_attitude - estimated_state.theta
            )
        }

        self.last_result = result

        return result

    def reset(self):
        self.last_result = None