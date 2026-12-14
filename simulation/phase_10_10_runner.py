"""
Phase 11 — Live Phase 10.10 simulation runner.

This module converts the validated Phase 10.10 closed-loop experiment into
an import-safe, one-physics-step-at-a-time runner for the Pygame application.

The control sequence and numerical parameters are retained from the
Phase 10.10 predictive attitude / RCS authority-reserve experiment.
No simulation is executed at import time.
"""

import math

from physics.landing_gear import calculate_tip_angle

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from estimation.estimated_state import EstimatedState
from estimation.sensor_estimator import SensorEstimator
from estimation.fuel_mass_estimator import FuelMassEstimator

from sensors.sensor_suite import SensorSuite
from sensors.accelerometer import Accelerometer
from sensors.gyroscope import Gyroscope

from control.altitude_controller import AltitudeController
from control.vertical_velocity_controller import VerticalVelocityController
from control.horizontal_position_controller import HorizontalPositionController
from control.horizontal_velocity_controller import HorizontalVelocityController
from control.thrust_vector_allocator import ThrustVectorAllocator
from control.desired_attitude_controller import DesiredAttitudeController
from control.integrated_guidance_controller import IntegratedGuidanceController
from control.attitude_controller import AttitudeController
from control.engine_rcs_coordinator import EngineRCSCoordinator
from control.coordinated_thrust_vector_allocator import (
    CoordinatedThrustVectorAllocator,
)
from control.horizontal_braking_guidance import HorizontalBrakingGuidance

from physics.integrator import simulation_step


class Phase1010Runner:
    """Owns one complete Phase 10.10 closed-loop flight simulation."""

    def __init__(self, terrain_steps=(), initial=None, sensor_noise=None, terrain_slopes=()):
        """
        terrain_steps: stepped ground, ((x_start, height), ...).
        terrain_slopes: sloped ground, ((x_start, dh/dx), ...), see SpacecraftConfig.
        initial: optional overrides of the start state, keys among
                 x, altitude, vx, vy, theta, omega.
        sensor_noise: optional dict, keys accel_std (m/s^2), accel_bias, gyro_std (rad/s),
                      gyro_bias, seed. Default is the noiseless Phase 10.10 setup.
        Guidance still assumes flat ground at config.ground_height.
        """
        # -------------------------------------------------------------
        # SCENARIO — unchanged from Phase 10.10
        # -------------------------------------------------------------
        self.config = SpacecraftConfig(
            terrain_steps=tuple(terrain_steps),
            terrain_slopes=tuple(terrain_slopes),
        )
        self.dt = self.config.dt

        self.max_simulation_time = 90.0
        self.target_x = 0.0
        self.target_altitude = 0.0
        self.ground_y = self.config.ground_height

        self.initial_x = 20.0
        self.initial_altitude = 100.0
        self.initial_vx = 0.0
        self.initial_vy = -2.0
        self.initial_theta = 0.0
        self.initial_omega = 0.0

        for key, value in (initial or {}).items():
            setattr(self, "initial_" + key, float(value))

        self.max_descent_speed = 2.5
        self.braking_margin = 0.70
        self.max_tilt_angle = math.radians(10.0)

        self.max_horizontal_velocity = 2.0
        self.max_horizontal_acceleration = 0.20
        self.max_horizontal_deceleration = 0.20
        self.max_climb_velocity = 2.0
        self.max_upward_acceleration = 0.30
        self.max_downward_acceleration = 0.30
        self.max_angular_velocity = 0.20
        self.max_angular_acceleration = 0.10

        self.touchdown_centre_height = (
            self.ground_y + abs(self.config.landing_foot_center_y)
        )

        # -------------------------------------------------------------
        # ACTUAL SPACECRAFT STATE
        # -------------------------------------------------------------
        self.state = SpacecraftState(
            x=self.initial_x,
            y=self.ground_y + self.initial_altitude,
            vx=self.initial_vx,
            vy=self.initial_vy,
            theta=self.initial_theta,
            omega=self.initial_omega,
        )

        initial_estimate = EstimatedState(
            x=self.state.x,
            y=self.state.y,
            vx=self.state.vx,
            vy=self.state.vy,
            theta=self.state.theta,
            omega=self.state.omega,
            time=self.state.time,
        )

        # -------------------------------------------------------------
        # SENSORS AND ESTIMATORS — same noiseless setup as experiment
        # -------------------------------------------------------------
        noise = dict(sensor_noise or {})
        self.sensor_suite = SensorSuite(
            accelerometer=Accelerometer(
                noise_std=noise.get("accel_std", 0.0),
                bias_x=noise.get("accel_bias", 0.0),
                bias_y=noise.get("accel_bias", 0.0),
                seed=noise.get("seed"),
            ),
            gyroscope=Gyroscope(
                noise_std=noise.get("gyro_std", 0.0),
                bias=noise.get("gyro_bias", 0.0),
                seed=noise.get("seed"),
            ),
        )

        self.sensor_estimator = SensorEstimator(
            sensor_suite=self.sensor_suite,
            initial_state=initial_estimate,
        )

        self.fuel_estimator = FuelMassEstimator(
            config=self.config,
            initial_fuel=self.config.initial_fuel,
        )

        # -------------------------------------------------------------
        # GUIDANCE CONTROLLERS — same Phase 10.10 gains and limits
        # -------------------------------------------------------------
        self.altitude_controller = AltitudeController(
            kp=0.10,
            ki=0.0,
            kd=0.0,
            max_climb_velocity=self.max_climb_velocity,
            max_descent_velocity=self.max_descent_speed,
        )

        self.vertical_velocity_controller = VerticalVelocityController(
            kp=1.0,
            ki=0.0,
            kd=0.0,
            max_upward_acceleration=self.max_upward_acceleration,
            max_downward_acceleration=self.max_downward_acceleration,
        )

        self.horizontal_position_controller = HorizontalPositionController(
            kp=0.10,
            ki=0.0,
            kd=0.0,
            max_horizontal_velocity=self.max_horizontal_velocity,
        )

        self.horizontal_braking_guidance = HorizontalBrakingGuidance(
            braking_acceleration=self.max_horizontal_deceleration,
            max_velocity=self.max_horizontal_velocity,
        )

        self.horizontal_velocity_controller = HorizontalVelocityController(
            kp=1.0,
            ki=0.0,
            kd=0.0,
            max_acceleration=self.max_horizontal_acceleration,
            max_deceleration=self.max_horizontal_deceleration,
        )

        self.thrust_allocator = ThrustVectorAllocator(self.config)

        self.desired_attitude_controller = DesiredAttitudeController(
            max_tilt_angle=self.max_tilt_angle,
        )

        self.guidance_controller = IntegratedGuidanceController(
            altitude_controller=self.altitude_controller,
            vertical_velocity_controller=self.vertical_velocity_controller,
            horizontal_position_controller=self.horizontal_position_controller,
            horizontal_velocity_controller=self.horizontal_velocity_controller,
            thrust_vector_allocator=self.thrust_allocator,
            desired_attitude_controller=self.desired_attitude_controller,
            horizontal_braking_guidance=self.horizontal_braking_guidance,
        )

        self.attitude_controller = AttitudeController(
            angle_kp=0.50,
            angle_ki=0.0,
            angle_kd=0.0,
            rate_kp=1.0,
            rate_ki=0.0,
            rate_kd=0.0,
            max_angular_velocity=self.max_angular_velocity,
            max_angular_acceleration=self.max_angular_acceleration,
        )

        self.engine_rcs_coordinator = EngineRCSCoordinator()

        self.coordinated_allocator = CoordinatedThrustVectorAllocator(
            attitude_controller=self.attitude_controller,
            max_tilt_angle=self.max_tilt_angle,
            max_gimbal_angle=self.config.max_gimbal_angle,
            max_rcs_torque=40.0,
            engine_arm=2.0,
            search_samples=2001,
            rcs_torque_reserve_fraction=0.25,
        )

        # -------------------------------------------------------------
        # RUN STATE / DIAGNOSTICS
        # -------------------------------------------------------------
        self.steps = 0
        self.done = False
        self.terminal_status = "AIRBORNE"
        self.terminal_reason = None
        self.telemetry_history = []

        # Post-touchdown settle check: after first contact the engine is cut
        # and physics keeps running until the lander has been continuously
        # SAFE_LANDING for settle_time, or max_settle_time expires.
        self.settle_time = 1.0
        self.max_settle_time = 5.0
        self.touchdown_time = None
        self.stable_steps = 0

        # Terminal hold: in the last few metres the lander waits (hovers) until it
        # is over the pad and slow, instead of touching down mid-manoeuvre with a
        # tilted hull. Capped so a stuck alignment cannot burn all the fuel.
        self.hold_start_clearance = 6.0
        self.hold_height = 4.0
        self.commit_clearance = 1.5
        self.hold_position_tolerance = 1.0
        self.hold_velocity_tolerance = 0.3
        self.max_hold_time = 12.0
        self.hold_time = 0.0
        self.holding = False

        # After a crash or tip-over the physics keeps running (engine off)
        # for run_on_time so the animation shows what happens, then ends.
        self.run_on_time = 8.0  # cap; ends earlier once at rest
        self.pending_status = None
        self.pending_time = None
        self.crash_reasons = []
        self.tip_angle_degrees = math.degrees(calculate_tip_angle(self.config))

        self.last_telemetry = {
            "throttle": 0.0,
            "gimbal_angle": 0.0,
            "rcs_torque": 0.0,
            "active_thrusters": {},
            "landing_classification": "AIRBORNE",
            "contact": {},
        }

    @staticmethod
    def _clamp(value, lower, upper):
        return max(lower, min(upper, value))

    @staticmethod
    def _wrap_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def _calculate_braking_descent_speed(self, altitude, estimated_mass):
        """Exact braking-speed calculation from the Phase 10.10 experiment."""
        height = max(
            0.0,
            altitude - self.touchdown_centre_height,
        )

        max_net_upward_acceleration = (
            self.config.max_thrust / estimated_mass
            - self.config.lunar_gravity
        )

        usable_braking_acceleration = max(
            0.0,
            self.braking_margin * max_net_upward_acceleration,
        )

        if height <= 0.0 or usable_braking_acceleration <= 0.0:
            return 0.0

        return min(
            self.max_descent_speed,
            math.sqrt(2.0 * usable_braking_acceleration * height),
        )

    def _calculate_average_engine_thrust(
        self, thrust, throttle, estimated_fuel
    ):
        """Predict within-step fuel availability for torque compensation."""
        if throttle <= 0.0 or self.config.fuel_consumption_rate <= 0.0:
            return thrust

        predicted_burn_time = estimated_fuel / (
            self.config.fuel_consumption_rate * throttle
        )

        burn_fraction = self._clamp(
            predicted_burn_time / self.dt,
            0.0,
            1.0,
        )
        return thrust * burn_fraction

    def step(self):
        """
        Advance exactly one Phase 10.10 physics timestep.

        Returns the interface expected by PygameLanderApp:
            {"state": SpacecraftState, "telemetry": dict, "done": bool}
        """
        if self.done:
            return {
                "state": self.state,
                "telemetry": self.last_telemetry,
                "done": True,
            }

        if self.state.time >= self.max_simulation_time:
            self.done = True
            self.terminal_status = "TIME_LIMIT"
            self.terminal_reason = "Maximum simulation time reached."
            return {
                "state": self.state,
                "telemetry": self.last_telemetry,
                "done": True,
            }

        # The flight-control system reads estimated state and estimated mass.
        estimated_state = self.sensor_estimator.estimated_state
        estimated_mass = self.fuel_estimator.estimated_mass
        estimated_fuel = self.fuel_estimator.estimated_fuel

        # Height the slopes add under the lander (0 on flat ground).
        slope_offset = self.config.slope_height_at(estimated_state.x)

        # Dynamic descent-speed limit, as in the validated experiment.
        safe_descent_speed = self._calculate_braking_descent_speed(
            altitude=estimated_state.y - slope_offset,
            estimated_mass=estimated_mass,
        )

        self.altitude_controller.pid.output_limits = (
            -safe_descent_speed,
            self.max_climb_velocity,
        )

        # Terminal hold gate (see __init__).
        clearance = (
            estimated_state.y - slope_offset - self.touchdown_centre_height
        )
        aligned = (
            abs(estimated_state.x - self.target_x) < self.hold_position_tolerance
            and abs(estimated_state.vx) < self.hold_velocity_tolerance
        )
        self.holding = (
            self.commit_clearance < clearance < self.hold_start_clearance
            and not aligned
            and self.hold_time < self.max_hold_time
            and self.touchdown_time is None
        )
        target_altitude = self.target_altitude
        if self.holding:
            self.hold_time += self.dt
            target_altitude = (
                abs(self.config.landing_foot_center_y) + self.hold_height
            )

        # 1. Integrated horizontal and vertical guidance.
        guidance_result = self.guidance_controller.update(
            target_x=self.target_x,
            target_altitude=target_altitude,
            estimated_state=estimated_state,
            estimated_mass=estimated_mass,
            dt=self.dt,
            ground_y=self.ground_y + slope_offset,
        )

        allocation = guidance_result["allocation"]

        desired_thrust_angle = allocation["requested_thrust_angle"]
        required_fx = allocation["required_thrust_x"]
        required_fy = allocation["required_thrust_y"]

        estimated_requested_thrust = min(
            self.config.max_thrust,
            math.hypot(required_fx, required_fy),
        )

        if self.config.moment_of_inertia is not None:
            estimated_inertia = self.config.moment_of_inertia
        else:
            estimated_inertia = (
                estimated_mass
                * (self.config.width ** 2 + self.config.height ** 2)
                / 12.0
            )

        # 2. Coordinated body-attitude / engine-gimbal allocation.
        coordinated_result = self.coordinated_allocator.allocate(
            desired_thrust_angle=desired_thrust_angle,
            estimated_state=estimated_state,
            thrust=estimated_requested_thrust,
            moment_of_inertia=estimated_inertia,
            dt=self.dt,
        )

        desired_body_attitude = coordinated_result["desired_body_attitude"]
        requested_gimbal = coordinated_result["requested_gimbal"]
        commanded_gimbal = coordinated_result["commanded_gimbal"]

        desired_angular_acceleration = self.attitude_controller.update(
            target_angle=desired_body_attitude,
            estimated_state=estimated_state,
            dt=self.dt,
        )

        allocator_preview_error = (
            desired_angular_acceleration
            - coordinated_result["desired_angular_acceleration"]
        )

        actual_thrust_angle = (
            estimated_state.theta + commanded_gimbal
        )

        # 3. Recompute achievable thrust using the allocated thrust direction.
        feasible_thrust = max(
            0.0,
            required_fx * math.sin(actual_thrust_angle)
            + required_fy * math.cos(actual_thrust_angle),
        )

        throttle = (
            self._clamp(
                feasible_thrust / self.config.max_thrust,
                0.0,
                1.0,
            )
            if self.config.max_thrust > 0.0
            else 0.0
        )

        commanded_thrust = throttle * self.config.max_thrust

        average_engine_thrust = self._calculate_average_engine_thrust(
            thrust=commanded_thrust,
            throttle=throttle,
            estimated_fuel=estimated_fuel,
        )

        # 4. Limit angular acceleration to available RCS authority.
        actual_engine_torque_estimate = (
            -2.0
            * average_engine_thrust
            * math.sin(commanded_gimbal)
        )

        raw_required_rcs_torque = (
            estimated_inertia * desired_angular_acceleration
            - actual_engine_torque_estimate
        )

        raw_rcs_saturated = abs(raw_required_rcs_torque) > 40.0 + 1e-9

        minimum_feasible_alpha = (
            actual_engine_torque_estimate - 40.0
        ) / estimated_inertia

        maximum_feasible_alpha = (
            actual_engine_torque_estimate + 40.0
        ) / estimated_inertia

        feasible_angular_acceleration = self._clamp(
            desired_angular_acceleration,
            minimum_feasible_alpha,
            maximum_feasible_alpha,
        )

        angular_acceleration_limited = (
            abs(
                feasible_angular_acceleration
                - desired_angular_acceleration
            ) > 1e-9
        )

        # 5. Unified engine/RCS coordination.
        coordinator_result = self.engine_rcs_coordinator.update(
            thrust=average_engine_thrust,
            gimbal_angle=commanded_gimbal,
            estimated_state=estimated_state,
            estimated_mass=estimated_mass,
            config=self.config,
            desired_angular_acceleration=feasible_angular_acceleration,
        )

        active_thrusters = coordinator_result["active_thrusters"]

        # After first ground contact the engine and RCS stay off.
        settling = self.touchdown_time is not None

        if settling:
            throttle = 0.0
            commanded_thrust = 0.0
            commanded_gimbal = 0.0
            active_thrusters = {name: False for name in active_thrusters}

        # 6. Advance actual physics with landing contact enabled.
        old_vx = self.state.vx
        old_vy = self.state.vy

        try:
            physics_result = simulation_step(
                state=self.state,
                config=self.config,
                throttle=throttle,
                gimbal_angle=commanded_gimbal,
                active_thrusters=active_thrusters,
                enable_ground_contact=True,
            )
        except RuntimeError:
            # Contact solver gave up on a tumbling body: only acceptable
            # while showing a crash/tip run-on, then end with that status.
            if self.pending_status is None:
                raise
            self.done = True
            self.terminal_status = self.pending_status
            self.terminal_reason = "Contact solver stopped during run-on."
            return {
                "state": self.state,
                "telemetry": self.last_telemetry,
                "done": True,
            }

        landing_diagnostics = physics_result["ground_contact_diagnostics"]
        landing_classification = physics_result["landing_classification"]

        contact_data = landing_diagnostics["contact"]
        collision_data = landing_diagnostics["collision"]
        impact_data = landing_diagnostics["impact"]
        stability_data = landing_diagnostics["landing_stability"]

        actual_ax = (self.state.vx - old_vx) / self.dt
        actual_ay = (self.state.vy - old_vy) / self.dt

        # 7. Update fuel estimate.
        self.fuel_estimator.update(
            throttle=throttle,
            dt=self.dt,
        )

        # 8. Update state estimator from actual simulated sensor measurements.
        sensor_result = self.sensor_estimator.update(
            spacecraft_state=self.state,
            ax=actual_ax,
            ay=actual_ay,
            dt=self.dt,
            gravity=self.config.lunar_gravity,
            # The altimeter measures height above the real ground under the lander.
            ground_y=self.ground_y + self.config.slope_height_at(self.state.x),
        )
        estimated_state = sensor_result.estimated_state

        # 9. Build live telemetry. Keep the active-thruster mapping for effects.
        rcs_diagnostics = coordinator_result["rcs_diagnostics"]
        rcs_requested = rcs_diagnostics["requested_torque"]

        telemetry = {
            "time": self.state.time,
            "throttle": throttle,
            "thrust": commanded_thrust,
            "gimbal_angle": commanded_gimbal,
            "requested_gimbal": requested_gimbal,
            "desired_body_attitude": desired_body_attitude,
            "desired_angular_acceleration": desired_angular_acceleration,
            "engine_torque": physics_result["engine_torque"],
            "rcs_torque": physics_result["rcs_torque"],
            "net_average_torque": physics_result["average_torque"],
            "active_thrusters": dict(active_thrusters),
            "rcs_duty_cycle": coordinator_result["rcs_duty_cycle"],
            "rcs_saturated": raw_rcs_saturated,
            "rcs_mapper_saturated": coordinator_result["rcs_saturated"],
            "rcs_requested_torque_raw": raw_required_rcs_torque,
            "rcs_authority_margin": 40.0 - abs(rcs_requested),
            "allocator_within_rcs_reserve": coordinated_result["within_rcs_reserve"],
            "allocator_preview_error": allocator_preview_error,
            "angular_acceleration_limited": angular_acceleration_limited,
            "safe_descent_speed": safe_descent_speed,
            "desired_vertical_velocity": guidance_result["guidance"]["desired_vertical_velocity"],
            "desired_vertical_acceleration": guidance_result["guidance"]["desired_vertical_acceleration"],
            "desired_horizontal_velocity": guidance_result["guidance"]["desired_horizontal_velocity"],
            "desired_horizontal_acceleration": guidance_result["guidance"]["desired_horizontal_acceleration"],
            "estimated_x": estimated_state.x,
            "estimated_y": estimated_state.y,
            "estimated_vx": estimated_state.vx,
            "estimated_vy": estimated_state.vy,
            "estimated_theta": estimated_state.theta,
            "estimated_omega": estimated_state.omega,
            "estimated_mass": estimated_mass,
            "estimated_fuel": self.fuel_estimator.estimated_fuel,
            "actual_fuel": self.state.fuel,
            "ground_contact": contact_data["any_contact"],
            "left_foot_contact": contact_data["left_contact"],
            "right_foot_contact": contact_data["right_contact"],
            "contact": contact_data,
            "contact_count": (
                collision_data["contact_count"]
                if collision_data is not None else 0
            ),
            "collision_occurred": (
                collision_data["collision_occurred"]
                if collision_data is not None else False
            ),
            "impact": impact_data,
            "impact_vertical_speed": (
                impact_data["maximum_vertical_impact_speed"]
                if impact_data is not None else 0.0
            ),
            "impact_horizontal_contact_speed": (
                impact_data["maximum_horizontal_contact_speed"]
                if impact_data is not None else 0.0
            ),
            "impact_crashed": (
                impact_data["crashed"]
                if impact_data is not None else False
            ),
            "impact_status": (
                impact_data["status"]
                if impact_data is not None else "NO_CONTACT"
            ),
            "landing_stability": (
                stability_data["status"]
                if stability_data is not None else "NOT_EVALUATED"
            ),
            "landing_classification": (
                landing_classification
                if landing_classification is not None else "NONE"
            ),
            "position_estimation_error": math.hypot(
                self.state.x - estimated_state.x,
                self.state.y - estimated_state.y,
            ),
            "attitude_estimation_error": self._wrap_angle(
                self.state.theta - estimated_state.theta
            ),
            "engine_shutdown": False,
        }

        self.steps += 1
        self.telemetry_history.append(telemetry)

        # Terminal outcome: preserve the validated physical state and report
        # shutdown commands to the visualization without another physics step.
        final_status = None

        if self.pending_status is None:
            if self.touchdown_time is None:
                if landing_classification in {"SAFE_LANDING", "UNSTABLE_CONTACT"}:
                    # First contact: cut the engine and start the settle check.
                    self.touchdown_time = self.state.time
                    self.stable_steps = 0
                elif landing_classification in {"CRASHED", "TIPPED_OVER"}:
                    final_status = landing_classification

            if self.touchdown_time is not None and final_status is None:
                reasons = set((impact_data or {}).get("reasons", []))
                # A tilt/rate-only "crash" while resting may be rocking that
                # recovers, so it only resets the stable timer.
                rocking_only = reasons <= {
                    "EXCESSIVE_TILT",
                    "EXCESSIVE_ANGULAR_VELOCITY",
                }

                if landing_classification == "TIPPED_OVER":
                    final_status = "TIPPED_OVER"
                elif landing_classification == "CRASHED" and not rocking_only:
                    final_status = "CRASHED"
                else:
                    if landing_classification == "SAFE_LANDING":
                        self.stable_steps += 1
                    else:
                        self.stable_steps = 0

                    if self.stable_steps * self.dt >= self.settle_time:
                        final_status = "SAFE_LANDING"
                    elif (
                        self.state.time - self.touchdown_time
                        >= self.max_settle_time
                    ):
                        final_status = "UNSTABLE_CONTACT"
                    else:
                        # Not terminal yet: keep HUD/effects from calling it final.
                        telemetry["contact_classification"] = (
                            landing_classification
                        )
                        telemetry["landing_classification"] = "SETTLING"
                        telemetry["engine_shutdown"] = True

            if final_status in {"CRASHED", "TIPPED_OVER"}:
                # Lock the verdict now (explosion, banner) but keep simulating.
                self.pending_status = final_status
                self.pending_time = self.state.time
                if self.touchdown_time is None:
                    self.touchdown_time = self.state.time
                self.crash_reasons = list(
                    (impact_data or {}).get("reasons", [])
                )
                if final_status == "TIPPED_OVER":
                    # The tilt is the tipping itself; do not list it twice.
                    self.crash_reasons = [
                        r for r in self.crash_reasons if r != "EXCESSIVE_TILT"
                    ] + ["TIPPED_OVER"]
                final_status = None

        if self.pending_status is not None:
            telemetry["landing_classification"] = self.pending_status
            telemetry["engine_shutdown"] = True
            elapsed = self.state.time - self.pending_time
            at_rest = (
                elapsed >= 1.0
                and math.hypot(self.state.vx, self.state.vy) < 0.05
                and abs(self.state.omega) < 0.05
            )
            run_on_over = elapsed >= self.run_on_time or at_rest
            if run_on_over:
                final_status = self.pending_status

        telemetry["tilt_degrees"] = math.degrees(abs(self.state.theta))
        telemetry["terminal_hold"] = self.holding
        telemetry["tip_angle_degrees"] = self.tip_angle_degrees
        telemetry["settle_elapsed"] = self.stable_steps * self.dt
        telemetry["settle_required"] = self.settle_time
        telemetry["crash_reasons"] = list(self.crash_reasons)

        if final_status is not None:
            landing_classification = final_status
            telemetry["landing_classification"] = final_status
            self.done = True
            self.terminal_status = final_status
            telemetry["engine_shutdown"] = True
            telemetry["throttle"] = 0.0
            telemetry["thrust"] = 0.0
            telemetry["gimbal_angle"] = 0.0
            telemetry["rcs_torque"] = 0.0
            telemetry["active_thrusters"] = {
                name: False for name in active_thrusters
            }

        # Detect numerical failure exactly as the experiment did.
        finite_state = all(
            math.isfinite(value)
            for value in (
                self.state.x,
                self.state.y,
                self.state.vx,
                self.state.vy,
                self.state.theta,
                self.state.omega,
            )
        )

        if not finite_state:
            self.done = True
            self.terminal_status = "NUMERICAL_FAILURE"
            self.terminal_reason = "Non-finite spacecraft state detected."

        elif self.state.y < self.ground_y - 5.0:
            self.done = True
            self.terminal_status = "GROUND_PENETRATION"
            self.terminal_reason = "Spacecraft fell below ground limit."

        elif self.state.time >= self.max_simulation_time:
            self.done = True
            self.terminal_status = "TIME_LIMIT"
            self.terminal_reason = "Maximum simulation time reached."

        telemetry["terminal_status"] = self.terminal_status
        telemetry["terminal_reason"] = self.terminal_reason

        self.last_telemetry = telemetry

        return {
            "state": self.state,
            "telemetry": telemetry,
            "done": self.done,
        }
