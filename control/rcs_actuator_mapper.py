from math import isfinite

from physics.rcs import calculate_rcs_effects
from physics.rotation import calculate_moment_of_inertia


class RCSActuatorMapper:
    """
    Converts desired angular acceleration into discrete RCS commands.

    Supports:
        1. Actual SpacecraftState (legacy interface)
        2. EstimatedState + estimated_mass

    Uses signed pulse-density modulation (PDM) to approximate the
    requested torque over multiple simulation steps.

    Coordinate convention:
        Positive torque = clockwise.
        Negative torque = anticlockwise.

    The signed accumulator is deliberately NOT reset when torque
    reverses. This preserves fractional actuator demand across
    reversals instead of discarding it.
    """

    def __init__(self):
        # Signed residual demand, measured in pulse-equivalent units.
        # Positive residual requests clockwise impulse; negative residual
        # requests anticlockwise impulse.
        self.pulse_accumulator = 0.0

    def update(
        self,
        desired_angular_acceleration,
        state,
        config,
        estimated_mass=None,
    ):
        # ----------------------------------------
        # STEP 0: INPUT VALIDATION
        # ----------------------------------------
        if not isfinite(desired_angular_acceleration):
            raise ValueError(
                "Desired angular acceleration must be finite"
            )

        if not isfinite(state.theta):
            raise ValueError(
                "Spacecraft orientation must be finite"
            )

        # ----------------------------------------
        # STEP 1: CALCULATE MOMENT OF INERTIA
        # ----------------------------------------
        if estimated_mass is not None:
            if not isfinite(estimated_mass) or estimated_mass <= 0:
                raise ValueError(
                    "Estimated mass must be positive and finite"
                )

            if config.moment_of_inertia is not None:
                inertia = config.moment_of_inertia
            else:
                inertia = (
                    estimated_mass
                    * (config.width ** 2 + config.height ** 2)
                    / 12.0
                )
        else:
            # Backward-compatible legacy interface.
            inertia = calculate_moment_of_inertia(state, config)

        if not isfinite(inertia) or inertia <= 0:
            raise ValueError(
                "Moment of inertia must be positive and finite"
            )

        # ----------------------------------------
        # STEP 2: CONVERT ACCELERATION TO TORQUE
        # ----------------------------------------
        requested_torque = (
            desired_angular_acceleration * inertia
        )

        # ----------------------------------------
        # STEP 3: DETERMINE RCS TORQUE CAPACITY
        # ----------------------------------------
        clockwise_effects = calculate_rcs_effects(
            state,
            {
                "upper": True,
                "lower": True,
            },
        )

        anticlockwise_effects = calculate_rcs_effects(
            state,
            {
                "upper_reverse": True,
                "lower_reverse": True,
            },
        )

        max_clockwise_torque = clockwise_effects["total_torque"]
        max_anticlockwise_torque = abs(
            anticlockwise_effects["total_torque"]
        )

        if (
            not isfinite(max_clockwise_torque)
            or not isfinite(max_anticlockwise_torque)
            or max_clockwise_torque <= 0
            or max_anticlockwise_torque <= 0
        ):
            raise ValueError(
                "RCS torque capacity must be positive and finite"
            )

        # ----------------------------------------
        # STEP 4: SATURATE REQUESTED TORQUE
        # ----------------------------------------
        saturated_torque = max(
            -max_anticlockwise_torque,
            min(max_clockwise_torque, requested_torque),
        )

        rcs_saturated = (
            abs(requested_torque - saturated_torque) > 1e-9
        )

        # ----------------------------------------
        # STEP 5: CALCULATE DIRECTIONAL DUTY CYCLE
        # ----------------------------------------
        if saturated_torque > 0.0:
            direction = 1
            duty_cycle = (
                saturated_torque / max_clockwise_torque
            )
        elif saturated_torque < 0.0:
            direction = -1
            duty_cycle = (
                abs(saturated_torque) / max_anticlockwise_torque
            )
        else:
            direction = 0
            duty_cycle = 0.0

        # Protect against tiny floating-point excursions.
        duty_cycle = max(0.0, min(1.0, duty_cycle))

        # ----------------------------------------
        # STEP 6: SIGNED PULSE-DENSITY MODULATION
        # ----------------------------------------
        # Accumulate signed demand. Do not clear residual demand when
        # the requested direction changes.
        self.pulse_accumulator += direction * duty_cycle

        fire = False
        pulse_direction = 0

        if self.pulse_accumulator >= 1.0 - 1e-12:
            fire = True
            pulse_direction = 1
            self.pulse_accumulator -= 1.0

        elif self.pulse_accumulator <= -1.0 + 1e-12:
            fire = True
            pulse_direction = -1
            self.pulse_accumulator += 1.0

        active_thrusters = {
            "upper": False,
            "lower": False,
            "upper_reverse": False,
            "lower_reverse": False,
        }

        # Fire according to the sign of the accumulated net demand,
        # not merely the latest command direction.
        if fire and pulse_direction == 1:
            active_thrusters["upper"] = True
            active_thrusters["lower"] = True

        elif fire and pulse_direction == -1:
            active_thrusters["upper_reverse"] = True
            active_thrusters["lower_reverse"] = True

        # ----------------------------------------
        # STEP 7: CALCULATE ACTUAL RCS EFFECTS
        # ----------------------------------------
        actual_effects = calculate_rcs_effects(
            state,
            active_thrusters,
        )

        actual_torque = actual_effects["total_torque"]

        # ----------------------------------------
        # STEP 8: RETURN DIAGNOSTICS
        # ----------------------------------------
        return {
            "requested_angular_acceleration":
                desired_angular_acceleration,

            "requested_torque":
                requested_torque,

            "saturated_torque":
                saturated_torque,

            "actual_torque":
                actual_torque,

            "moment_of_inertia":
                inertia,

            "duty_cycle":
                duty_cycle,

            "rcs_saturated":
                rcs_saturated,

            "active_thrusters":
                active_thrusters,

            "pulse_fired":
                fire,

            "pulse_direction":
                pulse_direction,

            "pulse_accumulator":
                self.pulse_accumulator,

            "actual_force_x":
                actual_effects["force_x"],

            "actual_force_y":
                actual_effects["force_y"],

            "thruster_diagnostics":
                actual_effects["thruster_diagnostics"],
        }

    def reset(self):
        """Clear the PDM residual before a new independent simulation."""
        self.pulse_accumulator = 0.0
