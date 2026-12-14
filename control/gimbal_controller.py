import math


class GimbalController:
    """
    Converts desired horizontal acceleration into an engine gimbal command.

    Coordinate convention:
        +X = right
        +Y = up
        Positive angle = clockwise
        theta = 0 means upright
    """

    def __init__(self, max_gimbal_angle):
        if not math.isfinite(max_gimbal_angle):
            raise ValueError("Maximum gimbal angle must be finite.")

        if max_gimbal_angle <= 0:
            raise ValueError("Maximum gimbal angle must be positive.")

        self.max_gimbal_angle = max_gimbal_angle
        self.last_result = None

    def update(
        self,
        desired_horizontal_acceleration,
        estimated_state,
        estimated_mass,
        actual_thrust
    ):
        values = [
            desired_horizontal_acceleration,
            estimated_state.theta,
            estimated_mass,
            actual_thrust
        ]

        if not all(math.isfinite(value) for value in values):
            raise ValueError("All inputs must be finite.")

        if estimated_mass <= 0:
            raise ValueError("Estimated mass must be positive.")

        if actual_thrust < 0:
            raise ValueError("Thrust cannot be negative.")

        theta = estimated_state.theta

        # No engine thrust means no horizontal acceleration authority.
        if actual_thrust == 0:
            result = {
                "requested_gimbal_angle": 0.0,
                "gimbal_angle": 0.0,
                "saturated": desired_horizontal_acceleration != 0.0,
                "desired_horizontal_acceleration":
                    desired_horizontal_acceleration,
                "achievable_horizontal_acceleration": 0.0,
                "absolute_thrust_angle": theta
            }

            self.last_result = result
            return result

        # Calculate the required absolute thrust angle.
        sin_phi = (
            estimated_mass * desired_horizontal_acceleration
            / actual_thrust
        )

        # Check whether the requested acceleration is physically achievable.
        sin_phi_clamped = max(-1.0, min(1.0, sin_phi))

        absolute_thrust_angle = math.asin(sin_phi_clamped)

        # Convert world-relative thrust angle into body-relative gimbal angle.
        requested_gimbal_angle = absolute_thrust_angle - theta

        # Apply physical gimbal limits.
        commanded_gimbal_angle = max(
            -self.max_gimbal_angle,
            min(self.max_gimbal_angle, requested_gimbal_angle)
        )

        # Actual thrust direction after gimbal limitation.
        actual_thrust_angle = theta + commanded_gimbal_angle

        # Calculate achievable horizontal acceleration.
        achievable_acceleration = (
            actual_thrust * math.sin(actual_thrust_angle)
            / estimated_mass
        )

        saturated = not math.isclose(
            requested_gimbal_angle,
            commanded_gimbal_angle,
            rel_tol=1e-9,
            abs_tol=1e-9
        )

        result = {
            "requested_gimbal_angle": requested_gimbal_angle,
            "gimbal_angle": commanded_gimbal_angle,
            "saturated": saturated,
            "desired_horizontal_acceleration":
                desired_horizontal_acceleration,
            "achievable_horizontal_acceleration":
                achievable_acceleration,
            "absolute_thrust_angle": actual_thrust_angle
        }

        self.last_result = result
        return result

    def reset(self):
        self.last_result = None