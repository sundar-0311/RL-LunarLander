
import math


class ThrustVectorAllocator:
    """
    Allocates engine throttle and gimbal commands
    while respecting physical actuator constraints.

    Coordinate convention:
        +X = Right
        +Y = Up
        Positive theta = Clockwise
        Positive gimbal = Clockwise
    """

    def __init__(self, config):
        self.config = config
        self.last_result = None

    def update(
        self,
        desired_horizontal_acceleration,
        desired_vertical_acceleration,
        estimated_state,
        estimated_mass
    ):

        # =====================================
        # STEP 1: INPUT VALIDATION
        # =====================================

        if estimated_state is None:
            raise ValueError("Estimated state cannot be None.")

        values = [
            desired_horizontal_acceleration,
            desired_vertical_acceleration,
            estimated_state.theta,
            estimated_mass,
            self.config.max_thrust,
            self.config.lunar_gravity,
            self.config.max_gimbal_angle
        ]

        if not all(math.isfinite(value) for value in values):
            raise ValueError("All inputs must be finite.")

        if estimated_mass <= 0:
            raise ValueError("Estimated mass must be positive.")

        if self.config.max_thrust < 0:
            raise ValueError("Maximum thrust cannot be negative.")

        if self.config.lunar_gravity <= 0:
            raise ValueError("Gravity must be positive.")

        if not 0 <= self.config.max_gimbal_angle <= math.pi / 2:
            raise ValueError("Invalid maximum gimbal angle.")

        # =====================================
        # STEP 2: CALCULATE REQUESTED FORCE
        # =====================================

        gravity = self.config.lunar_gravity

        required_thrust_x = (
            estimated_mass * desired_horizontal_acceleration
        )

        required_thrust_y = (
            estimated_mass
            * (desired_vertical_acceleration + gravity)
        )

        required_thrust = math.hypot(
            required_thrust_x,
            required_thrust_y
        )

        # =====================================
        # STEP 3: REQUESTED THRUST DIRECTION
        # =====================================

        if required_thrust > 1e-12:

            requested_thrust_angle = math.atan2(
                required_thrust_x,
                required_thrust_y
            )

            requested_gimbal_angle = math.atan2(
                math.sin(
                    requested_thrust_angle - estimated_state.theta
                ),
                math.cos(
                    requested_thrust_angle - estimated_state.theta
                )
            )

        else:

            requested_thrust_angle = estimated_state.theta
            requested_gimbal_angle = 0.0

        # =====================================
        # STEP 4: APPLY GIMBAL CONSTRAINT
        # =====================================

        max_gimbal = self.config.max_gimbal_angle

        commanded_gimbal_angle = max(
            -max_gimbal,
            min(max_gimbal, requested_gimbal_angle)
        )

        gimbal_saturated = not math.isclose(
            requested_gimbal_angle,
            commanded_gimbal_angle,
            rel_tol=0.0,
            abs_tol=1e-12
        )

        actual_thrust_angle = (
            estimated_state.theta + commanded_gimbal_angle
        )

        # =====================================
        # STEP 5: PROJECT FORCE ONTO ALLOWED
        #         ENGINE THRUST DIRECTION
        # =====================================

        thrust_direction_x = math.sin(actual_thrust_angle)
        thrust_direction_y = math.cos(actual_thrust_angle)

        projected_thrust = (
            required_thrust_x * thrust_direction_x
            + required_thrust_y * thrust_direction_y
        )

        # Engine cannot produce negative thrust.
        feasible_requested_thrust = max(
            0.0,
            projected_thrust
        )

        # =====================================
        # STEP 6: APPLY MAXIMUM THRUST LIMIT
        # =====================================

        max_thrust = self.config.max_thrust

        requested_throttle = (
            feasible_requested_thrust / max_thrust
            if max_thrust > 0
            else 0.0
        )

        throttle = max(
            0.0,
            min(1.0, requested_throttle)
        )

        actual_thrust = throttle * max_thrust

        thrust_saturated = (
            feasible_requested_thrust > max_thrust + 1e-12
        )

        # =====================================
        # STEP 7: ACHIEVABLE ACCELERATION
        # =====================================

        achievable_horizontal_acceleration = (
            actual_thrust
            * math.sin(actual_thrust_angle)
            / estimated_mass
        )

        achievable_vertical_acceleration = (
            actual_thrust
            * math.cos(actual_thrust_angle)
            / estimated_mass
            - gravity
        )

        # =====================================
        # STEP 8: DIAGNOSTICS
        # =====================================

        result = {

            "required_thrust_x": required_thrust_x,

            "required_thrust_y": required_thrust_y,

            "required_thrust": required_thrust,

            "feasible_requested_thrust":
                feasible_requested_thrust,

            "requested_thrust_angle":
                requested_thrust_angle,

            "requested_gimbal_angle":
                requested_gimbal_angle,

            "gimbal_angle":
                commanded_gimbal_angle,

            "requested_throttle":
                requested_throttle,

            "throttle":
                throttle,

            "actual_thrust":
                actual_thrust,

            "actual_thrust_angle":
                actual_thrust_angle,

            "desired_horizontal_acceleration":
                desired_horizontal_acceleration,

            "desired_vertical_acceleration":
                desired_vertical_acceleration,

            "achievable_horizontal_acceleration":
                achievable_horizontal_acceleration,

            "achievable_vertical_acceleration":
                achievable_vertical_acceleration,

            "gimbal_saturated":
                gimbal_saturated,

            "thrust_saturated":
                thrust_saturated,

            "saturated":
                gimbal_saturated or thrust_saturated
        }

        self.last_result = result

        return result

    def reset(self):
        self.last_result = None
