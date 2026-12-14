
"""
ENGINE THROTTLE CONTROLLER

Converts desired vertical acceleration into
a valid main-engine throttle command.

Coordinate convention:
    +Y = Up
    Gravity = Down
    Angles measured from vertical.

The controller uses estimated spacecraft mass.
It never accesses the actual physics state.
"""

import math


class ThrottleController:

    def __init__(self):

        self.last_throttle = 0.0
        self.last_required_thrust = 0.0
        self.last_achievable_acceleration = 0.0

    def update(
        self,
        desired_vertical_acceleration,
        estimated_mass,
        config,
        thrust_angle=0.0
    ):
        """
        Calculate the required engine throttle.

        Parameters:
            desired_vertical_acceleration:
                Desired net vertical acceleration (m/s^2).

            estimated_mass:
                Estimated spacecraft mass (kg).

            config:
                SpacecraftConfig instance.

            thrust_angle:
                Absolute engine thrust angle relative
                to vertical (radians).

        Returns:
            Dictionary containing throttle and diagnostics.
        """

        # =====================================
        # STEP 1: INPUT VALIDATION
        # =====================================

        values = {
            "desired_vertical_acceleration":
                desired_vertical_acceleration,

            "estimated_mass":
                estimated_mass,

            "thrust_angle":
                thrust_angle
        }

        for name, value in values.items():

            if not math.isfinite(value):

                raise ValueError(
                    f"{name} must be finite."
                )

        if estimated_mass <= 0:

            raise ValueError(
                "Estimated mass must be positive."
            )

        if config.max_thrust < 0:

            raise ValueError(
                "Maximum thrust cannot be negative."
            )

        if config.lunar_gravity <= 0:

            raise ValueError(
                "Lunar gravity must be positive."
            )

        # =====================================
        # STEP 2: CALCULATE THRUST DIRECTION
        # =====================================

        vertical_thrust_factor = math.cos(thrust_angle)

        if vertical_thrust_factor <= 0:

            raise ValueError(
                "Engine direction cannot generate "
                "upward vertical thrust."
            )

        # =====================================
        # STEP 3: CALCULATE REQUIRED VERTICAL FORCE
        # =====================================

        gravity = config.lunar_gravity

        required_vertical_thrust = (
            estimated_mass
            * (
                desired_vertical_acceleration
                + gravity
            )
        )

        # =====================================
        # STEP 4: CONVERT TO TOTAL ENGINE THRUST
        # =====================================

        required_thrust = (
            required_vertical_thrust
            / vertical_thrust_factor
        )

        # =====================================
        # STEP 5: CONVERT THRUST TO THROTTLE
        # =====================================

        if config.max_thrust == 0:

            requested_throttle = 0.0

        else:

            requested_throttle = (
                required_thrust
                / config.max_thrust
            )

        # =====================================
        # STEP 6: APPLY THROTTLE SATURATION
        # =====================================

        throttle = max(
            0.0,
            min(1.0, requested_throttle)
        )

        saturated = not math.isclose(
            throttle,
            requested_throttle,
            rel_tol=0.0,
            abs_tol=1e-12
        )

        # =====================================
        # STEP 7: CALCULATE ACHIEVABLE ACCELERATION
        # =====================================

        actual_thrust = (
            throttle * config.max_thrust
        )

        achievable_vertical_acceleration = (
            actual_thrust
            * vertical_thrust_factor
            / estimated_mass
            - gravity
        )

        # =====================================
        # STEP 8: STORE CONTROLLER DIAGNOSTICS
        # =====================================

        self.last_throttle = throttle

        self.last_required_thrust = required_thrust

        self.last_achievable_acceleration = (
            achievable_vertical_acceleration
        )

        # =====================================
        # STEP 9: RETURN RESULTS
        # =====================================

        return {

            "throttle": throttle,

            "requested_throttle":
                requested_throttle,

            "required_thrust":
                required_thrust,

            "actual_thrust":
                actual_thrust,

            "desired_vertical_acceleration":
                desired_vertical_acceleration,

            "achievable_vertical_acceleration":
                achievable_vertical_acceleration,

            "vertical_thrust_factor":
                vertical_thrust_factor,

            "thrust_angle":
                thrust_angle,

            "saturated":
                saturated
        }

    def reset(self):

        self.last_throttle = 0.0

        self.last_required_thrust = 0.0

        self.last_achievable_acceleration = 0.0
