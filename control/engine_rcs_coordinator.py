import math

from physics.torque import calculate_engine_torque
from control.rcs_actuator_mapper import RCSActuatorMapper


class EngineRCSCoordinator:
    """
    Coordinates attitude control, engine torque and RCS actuation.

    The RCS system handles both:
        1. Desired spacecraft angular acceleration.
        2. Compensation for main-engine torque.

    Coordinate convention:
        Positive torque = clockwise
        Negative torque = anticlockwise
    """

    def __init__(self):
        self.rcs_mapper = RCSActuatorMapper()
        self.last_result = None

    def update(
    self,
    thrust,
    gimbal_angle,
    estimated_state,
    estimated_mass,
    config,
    desired_angular_acceleration=0.0
):
        # =====================================
        # STEP 1: INPUT VALIDATION
        # =====================================

        values = [
            thrust,
            gimbal_angle,
            estimated_mass,
            estimated_state.theta,
            desired_angular_acceleration
        ]

        if not all(math.isfinite(value) for value in values):
            raise ValueError("All inputs must be finite.")

        if thrust < 0:
            raise ValueError("Thrust cannot be negative.")

        if estimated_mass < config.dry_mass:
            raise ValueError(
                "Estimated mass cannot be below dry mass."
            )

        if abs(gimbal_angle) > config.max_gimbal_angle + 1e-12:
            raise ValueError(
                "Gimbal angle exceeds configured maximum."
            )

        # =====================================
        # STEP 2: CALCULATE ENGINE TORQUE
        # =====================================

        engine_effects = calculate_engine_torque(
            estimated_state,
            config,
            thrust,
            gimbal_angle
        )

        engine_torque = engine_effects["torque"]

        # =====================================
        # STEP 3: COMBINE ATTITUDE AND ENGINE TORQUE
        # =====================================

        if not math.isfinite(desired_angular_acceleration):
            raise ValueError(
                "Desired angular acceleration must be finite."
            )

        # Calculate estimated moment of inertia.
        if config.moment_of_inertia is not None:

            inertia = config.moment_of_inertia

        else:

            inertia = (
                estimated_mass
                * (config.width ** 2 + config.height ** 2)
                / 12
            )

        if not math.isfinite(inertia) or inertia <= 0:
            raise ValueError(
                "Estimated moment of inertia must be positive."
            )

        # Torque required by the attitude controller.
        desired_attitude_torque = (
            inertia * desired_angular_acceleration
        )

        # RCS must compensate for engine torque while
        # simultaneously producing the requested attitude torque.
        requested_rcs_torque = (
            desired_attitude_torque - engine_torque
        )

        desired_rcs_acceleration = (
            requested_rcs_torque / inertia
        )

        # =====================================
        # STEP 4: CALCULATE REQUIRED TOTAL TORQUE
        # =====================================

        desired_total_torque = (
            inertia * desired_angular_acceleration
        )

        # =====================================
        # STEP 5: CALCULATE REQUIRED RCS TORQUE
        # =====================================

        requested_rcs_torque = (
            desired_total_torque - engine_torque
        )

        desired_rcs_acceleration = (
            requested_rcs_torque / inertia
        )

        # =====================================
        # STEP 6: COMMAND SINGLE RCS MAPPER
        # =====================================

        rcs_result = self.rcs_mapper.update(
            desired_angular_acceleration=desired_rcs_acceleration,
            state=estimated_state,
            config=config,
            estimated_mass=estimated_mass
        )

        actual_rcs_torque = rcs_result["actual_torque"]

        # =====================================
        # STEP 7: CALCULATE ACTUAL NET TORQUE
        # =====================================

        net_torque = (
            engine_torque + actual_rcs_torque
        )

        actual_angular_acceleration = (
            net_torque / inertia
        )

        # =====================================
        # STEP 8: DIAGNOSTICS
        # =====================================

        result = {

            "engine_thrust": thrust,

            "gimbal_angle": gimbal_angle,

            "engine_torque": engine_torque,

            "desired_angular_acceleration":
                desired_angular_acceleration,

            "desired_total_torque":
                desired_total_torque,

            "requested_rcs_torque":
                requested_rcs_torque,

            "actual_rcs_torque":
                actual_rcs_torque,

            "net_torque":
                net_torque,

            "actual_angular_acceleration":
                actual_angular_acceleration,

            "moment_of_inertia":
                inertia,

            "compensation_error":
                actual_rcs_torque - requested_rcs_torque,

            "rcs_saturated":
                rcs_result["rcs_saturated"],

            "rcs_duty_cycle":
                rcs_result["duty_cycle"],

            "active_thrusters":
                rcs_result["active_thrusters"],

            "rcs_diagnostics":
                rcs_result,

            "engine_diagnostics":
                engine_effects
        }

        self.last_result = result

        return result

    def reset(self):

        self.rcs_mapper.reset()
        self.last_result = None