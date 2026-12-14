import math


class GimbalTorqueAllocator:
    """
    Allocates a gimbal angle while respecting available RCS torque.

    Positive torque follows the project's clockwise-positive convention.
    """

    def __init__(
        self,
        max_gimbal_angle,
        max_rcs_torque=40.0,
        engine_arm=2.0,
    ):
        self.max_gimbal_angle = abs(max_gimbal_angle)
        self.max_rcs_torque = abs(max_rcs_torque)
        self.engine_arm = abs(engine_arm)

    def allocate(
        self,
        requested_gimbal,
        thrust,
        desired_angular_acceleration,
        moment_of_inertia,
    ):
        if moment_of_inertia <= 0:
            raise ValueError("Moment of inertia must be positive.")

        if thrust < 0:
            raise ValueError("Thrust cannot be negative.")

        requested_gimbal = max(
            -self.max_gimbal_angle,
            min(self.max_gimbal_angle, requested_gimbal),
        )

        # Required total torque for the desired angular acceleration.
        desired_torque = (
            moment_of_inertia * desired_angular_acceleration
        )

        # Engine torque coefficient.
        torque_coefficient = self.engine_arm * thrust

        # With zero thrust, gimbal produces no engine torque.
        if torque_coefficient <= 1e-12:
          commanded_gimbal = requested_gimbal
          engine_torque = 0.0
          required_rcs_torque = desired_torque

          feasible = (
              abs(required_rcs_torque)
              <= self.max_rcs_torque + 1e-9
          )

          return self._result(
              requested_gimbal,
              commanded_gimbal,
              engine_torque,
              desired_torque,
              required_rcs_torque,
              feasible,
          )

        # Required RCS torque:
        # tau_rcs = desired_torque + r*T*sin(gimbal)
        #
        # Enforce:
        # -max_rcs <= tau_rcs <= max_rcs

        lower_sine = (
            -self.max_rcs_torque - desired_torque
        ) / torque_coefficient

        upper_sine = (
            self.max_rcs_torque - desired_torque
        ) / torque_coefficient

        # Intersect with physically possible sine values.
        lower_sine = max(-1.0, lower_sine)
        upper_sine = min(1.0, upper_sine)

        physical_min = -self.max_gimbal_angle
        physical_max = self.max_gimbal_angle

        feasible_min = max(
            physical_min,
            math.asin(lower_sine),
        )

        feasible_max = min(
            physical_max,
            math.asin(upper_sine),
        )

        feasible = feasible_min <= feasible_max

        if feasible:
            # Preserve the requested thrust direction as much as possible.
            commanded_gimbal = max(
                feasible_min,
                min(feasible_max, requested_gimbal),
            )
        else:
            # No gimbal angle can satisfy the requested angular acceleration.
            # Choose the angle that minimizes the required RCS torque.
            ideal_sine = -desired_torque / torque_coefficient
            ideal_sine = max(-1.0, min(1.0, ideal_sine))

            ideal_gimbal = math.asin(ideal_sine)

            commanded_gimbal = max(
                physical_min,
                min(physical_max, ideal_gimbal),
            )

        engine_torque = (
            -self.engine_arm
            * thrust
            * math.sin(commanded_gimbal)
        )

        required_rcs_torque = desired_torque - engine_torque

        return self._result(
            requested_gimbal,
            commanded_gimbal,
            engine_torque,
            desired_torque,
            required_rcs_torque,
            feasible,
        )

    def _result(
        self,
        requested_gimbal,
        commanded_gimbal,
        engine_torque,
        desired_torque,
        required_rcs_torque,
        feasible=True,
    ):
        return {
            "requested_gimbal": requested_gimbal,
            "commanded_gimbal": commanded_gimbal,
            "engine_torque": engine_torque,
            "desired_torque": desired_torque,
            "required_rcs_torque": required_rcs_torque,
            "feasible": feasible,
            "rcs_within_limits": (
                abs(required_rcs_torque)
                <= self.max_rcs_torque + 1e-9
            ),
            "gimbal_adjusted": (
                abs(requested_gimbal - commanded_gimbal) > 1e-9
            ),
        }