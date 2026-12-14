import math

from physics.propulsion import update_propulsion
from physics.translation import update_translation
from physics.rotation import update_rotation
from physics.torque import calculate_engine_torque
from physics.rcs import calculate_rcs_effects

from physics.landing_gear import (
    calculate_landing_gear,
    detect_ground_contact,
    resolve_multiple_contact_collision,
    correct_ground_penetration,
    evaluate_impact_severity,
    evaluate_landing_stability,
    evaluate_tipping
)

def simulation_step(
    state,
    config,
    throttle,
    gimbal_angle=0.0,
    active_thrusters=None,
    thrust_angle=None,
    enable_ground_contact=False
):
    """
    Executes one complete spacecraft simulation step.

    Integrates:
        1. Propulsion and fuel consumption
        2. Engine thrust
        3. Engine torque
        4. RCS forces and torque
        5. Translation
        6. Rotation
        7. Simulation time
        8. Optional landing gear contact and collision resolution

    Uses the initial spacecraft orientation for force
    and torque calculations during this timestep.

    Handles partial engine burn when fuel runs out.
    
    Compatibility:
        gimbal_angle: Relative engine angle.
        thrust_angle: Legacy absolute world-frame angle.

    Ground contact is disabled by default to preserve
    compatibility with existing simulations.
    """

    # =========================================
    # 1. VALIDATE INITIAL STATE
    # =========================================

    state.validate(config)

        # =========================================
    # SAVE INITIAL GROUND CONTACT
    # =========================================

    initial_ground_contact = None

    if enable_ground_contact:

        initial_geometry = calculate_landing_gear(
            state,
            config
        )

        initial_ground_contact = detect_ground_contact(
            initial_geometry,
            config
        )

    # =========================================
    # 2. HANDLE LEGACY THRUST ANGLE
    # =========================================

    if thrust_angle is not None:

        if not math.isfinite(thrust_angle):
            raise ValueError("Thrust angle must be finite.")

        if gimbal_angle != 0.0:
            raise ValueError(
                "Specify either thrust_angle or gimbal_angle, not both."
            )

        # Convert absolute angle into relative gimbal angle.
        gimbal_angle = thrust_angle - state.theta

    if not math.isfinite(gimbal_angle):
        raise ValueError("Gimbal angle must be finite.")

    if abs(gimbal_angle) > config.max_gimbal_angle:
        raise ValueError("Gimbal angle exceeds configured limit.")

    # =========================================
    # 3. VALIDATE RCS COMMANDS
    # =========================================

    if active_thrusters is None:
        active_thrusters = {}

    if not isinstance(active_thrusters, dict):
        raise ValueError("Active thrusters must be a dictionary.")

    # =========================================
    # 4. TIMESTEP
    # =========================================

    dt = config.dt

    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("Timestep must be positive and finite.")

    # =========================================
    # 5. SAVE INITIAL CONDITIONS
    # =========================================

    initial_mass = state.get_mass(config)

    initial_theta = state.theta

    # Absolute engine thrust direction.
    thrust_angle = initial_theta + gimbal_angle

    # =========================================
    # 6. PROPULSION
    # =========================================

    propulsion_data = update_propulsion(
        state,
        config,
        throttle
    )

    thrust = propulsion_data["thrust"]

    fuel_consumed = propulsion_data["fuel_consumed"]

    burn_time = propulsion_data["actual_burn_time"]

    # =========================================
    # 7. UPDATED MASS
    # =========================================

    final_mass = state.get_mass(config)

    average_burn_mass = (
        initial_mass + final_mass
    ) / 2

    coast_time = max(0.0, dt - burn_time)

    # =========================================
    # 8. ENGINE TORQUE
    # =========================================

    engine_torque_data = calculate_engine_torque(
        state,
        config,
        thrust if burn_time > 0 else 0.0,
        gimbal_angle
    )

    engine_torque = (
        engine_torque_data["torque"]
        if burn_time > 0
        else 0.0
    )

    # =========================================
    # 9. RCS FORCE AND TORQUE
    # =========================================

    rcs_data = calculate_rcs_effects(
        state,
        active_thrusters
    )

    rcs_force_x = rcs_data["force_x"]

    rcs_force_y = rcs_data["force_y"]

    rcs_torque = rcs_data["total_torque"]

    # =========================================
    # 10. TRANSLATION DURING ENGINE BURN
    # =========================================

    burn_diagnostics = None

    coast_diagnostics = None

    if burn_time > 0:

        burn_diagnostics = update_translation(
            state,
            config,
            thrust=thrust,
            thrust_angle=thrust_angle,
            dt=burn_time,
            mass=average_burn_mass,
            external_force_x=rcs_force_x,
            external_force_y=rcs_force_y
        )

    # =========================================
    # 11. TRANSLATION DURING COAST
    # =========================================

    if coast_time > 0:

        coast_diagnostics = update_translation(
            state,
            config,
            thrust=0.0,
            thrust_angle=thrust_angle,
            dt=coast_time,
            mass=final_mass,
            external_force_x=rcs_force_x,
            external_force_y=rcs_force_y
        )

    # =========================================
    # 12. CALCULATE AVERAGE TORQUE
    # =========================================

    # Engine torque acts only during engine burn.
    # RCS torque acts throughout the timestep.

    average_torque = (
        engine_torque * burn_time
        + rcs_torque * dt
    ) / dt

    # =========================================
    # 13. UPDATE ROTATIONAL MOTION
    # =========================================

    rotation_diagnostics = update_rotation(
        state,
        config,
        torque=average_torque,
        dt=dt
    )

    # =========================================
    # 14. UPDATE SIMULATION TIME
    # =========================================

    state.time += dt

    # =========================================
    # 15. GROUND CONTACT, COLLISION AND LANDING CLASSIFICATION
    # =========================================

    ground_contact_diagnostics = None
    impact_diagnostics = None
    landing_stability_diagnostics = None
    final_landing_classification = None

    if enable_ground_contact:

        # Calculate updated landing gear geometry.
        landing_geometry = calculate_landing_gear(
            state,
            config
        )

        # Detect ground contact.
        ground_contact = detect_ground_contact(
            landing_geometry,
            config
        )

        collision_diagnostics = None
        penetration_diagnostics = None
        tipping_diagnostics = None

        # -----------------------------------------
        # A. IMPACT SEVERITY ASSESSMENT
        # -----------------------------------------

        if ground_contact["any_contact"]:

            # Assess incoming contact velocities BEFORE
            # collision resolution modifies spacecraft velocity.
            impact_diagnostics = evaluate_impact_severity(
                state,
                landing_geometry,
                config
            )

            # -----------------------------------------
            # B. CRASH CLASSIFICATION
            # -----------------------------------------

            if ground_contact["any_contact"]:

                persistent_contact = (
                    initial_ground_contact["any_contact"]
                )

                restitution = (
                    0.0 if persistent_contact else 0.1
                )

                # Resolve simultaneous landing gear contacts.
                collision_diagnostics = (
                    resolve_multiple_contact_collision(
                        state=state,
                        geometry=landing_geometry,
                        config=config,
                        restitution=restitution,
                        friction_coefficient=0.6
                    )
                )

                if not collision_diagnostics["converged"]:
                    raise RuntimeError(
                        "Ground collision solver failed to converge."
                    )

                # Correct remaining penetration.
                penetration_diagnostics = (
                    correct_ground_penetration(
                        state,
                        config
                    )
                )

                # Recalculate geometry after correction.
                landing_geometry = calculate_landing_gear(
                    state,
                    config
                )

                ground_contact = detect_ground_contact(
                    landing_geometry,
                    config
                )

                # -----------------------------------------
                # C. FINAL LANDING STABILITY
                # -----------------------------------------

                landing_stability_diagnostics = (
                    evaluate_landing_stability(
                        state,
                        landing_geometry,
                        config
                    )
                )

                # -----------------------------------------
                # D. FINAL LANDING CLASSIFICATION
                # -----------------------------------------

                tipping_diagnostics = evaluate_tipping(
                    state,
                    config,
                    ground_contact
                )

                # Tip-over is more specific than a generic tilt crash.
                if tipping_diagnostics["tipped"]:

                    final_landing_classification = "TIPPED_OVER"

                elif impact_diagnostics["crashed"]:

                    final_landing_classification = "CRASHED"

                elif landing_stability_diagnostics["status"] == "SAFE_LANDING":

                    final_landing_classification = "SAFE_LANDING"

                elif landing_stability_diagnostics["status"] == "AIRBORNE":

                    final_landing_classification = "AIRBORNE"

                else:

                    final_landing_classification = "UNSTABLE_CONTACT"

        # -----------------------------------------
        # D. FINAL DIAGNOSTICS
        # -----------------------------------------

        ground_contact_diagnostics = {
            "contact": ground_contact,
            "collision": collision_diagnostics,
            "penetration_correction": penetration_diagnostics,
            "geometry": landing_geometry,
            "impact": impact_diagnostics,
            "landing_stability": landing_stability_diagnostics,
            "tipping": tipping_diagnostics,
            "classification": final_landing_classification
        }

    # =========================================
    # 16. VALIDATE FINAL STATE
    # =========================================

    state.validate(config)

    # =========================================
    # 16. RETURN DIAGNOSTICS
    # =========================================

    return {

        "initial_mass": initial_mass,

        "final_mass": final_mass,

        "thrust": thrust,

        "fuel_consumed": fuel_consumed,

        "remaining_fuel": state.fuel,

        "burn_time": burn_time,

        "coast_time": coast_time,

        "average_burn_mass": average_burn_mass,

        "thrust_angle": thrust_angle,

        "gimbal_angle": gimbal_angle,

        "engine_torque": engine_torque,

        "rcs_force_x": rcs_force_x,

        "rcs_force_y": rcs_force_y,

        "rcs_torque": rcs_torque,

        "average_torque": average_torque,

        "burn_diagnostics": burn_diagnostics,

        "coast_diagnostics": coast_diagnostics,

        "engine_torque_diagnostics": engine_torque_data,

        "rcs_diagnostics": rcs_data,

        "rotation_diagnostics": rotation_diagnostics,

        "position": (state.x, state.y),

        "velocity": (state.vx, state.vy),

        "orientation": state.theta,

        "angular_velocity": state.omega,

        "ground_contact_diagnostics": ground_contact_diagnostics,

        "landing_classification": final_landing_classification,

        "simulation_time": state.time
    }
