import math


class CoordinatedThrustVectorAllocator:
    """
    Jointly allocates desired body attitude and engine gimbal angle.

    The current-step thrust direction is evaluated from CURRENT body
    attitude + commanded gimbal, matching the direction used by the
    translational physics. A one-step attitude prediction is included as
    a secondary continuity term; the allocator never assumes the body
    instantly reaches its target attitude.

    The allocator searches for a body-attitude/gimbal split that:
      1. Aligns the current actual thrust vector with the requested vector
         as closely as gimbal and torque limits permit.
      2. Minimizes the body rotation required from the current attitude.
      3. Keeps the predicted engine-compensation RCS torque within limits
         whenever a feasible split exists.

    The predicted angular acceleration is obtained by previewing the
    existing cascaded AttitudeController PIDs WITHOUT mutating their state.
    The real AttitudeController.update() must still be called exactly once
    per simulation timestep using the returned desired_body_attitude.

    Coordinate convention:
        Positive theta = clockwise
        Positive gimbal = clockwise
        Positive torque = clockwise
    """

    def __init__(
        self,
        attitude_controller,
        max_tilt_angle,
        max_gimbal_angle,
        max_rcs_torque=40.0,
        engine_arm=2.0,
        search_samples=2001,
        rcs_torque_reserve_fraction=0.25,
    ):
        if attitude_controller is None:
            raise ValueError("An attitude controller is required.")

        values = (
            max_tilt_angle,
            max_gimbal_angle,
            max_rcs_torque,
            engine_arm,
            rcs_torque_reserve_fraction,
        )
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Allocator limits must be finite.")

        if max_tilt_angle <= 0 or max_tilt_angle > math.pi / 2:
            raise ValueError("max_tilt_angle must be in (0, pi/2].")
        if max_gimbal_angle < 0 or max_gimbal_angle > math.pi / 2:
            raise ValueError("max_gimbal_angle must be in [0, pi/2].")
        if max_rcs_torque < 0:
            raise ValueError("max_rcs_torque cannot be negative.")
        if engine_arm < 0:
            raise ValueError("engine_arm cannot be negative.")
        if not 0.0 <= rcs_torque_reserve_fraction < 1.0:
            raise ValueError(
                "rcs_torque_reserve_fraction must be in [0, 1)."
            )
        if not isinstance(search_samples, int) or search_samples < 3:
            raise ValueError("search_samples must be an integer >= 3.")

        self.attitude_controller = attitude_controller
        self.max_tilt_angle = max_tilt_angle
        self.max_gimbal_angle = max_gimbal_angle
        self.max_rcs_torque = max_rcs_torque
        self.engine_arm = engine_arm
        self.search_samples = search_samples
        self.rcs_torque_reserve_fraction = rcs_torque_reserve_fraction
        self.last_result = None

    @staticmethod
    def _wrap(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _clamp(value, lower, upper):
        return max(lower, min(upper, value))

    @classmethod
    def _preview_pid(cls, pid, setpoint, measurement, dt):
        """
        Return the output PIDController.update() would produce, without
        changing integral, previous_error, diagnostic terms, or output.
        Mirrors the project's PIDController implementation.
        """
        if dt <= 0 or not math.isfinite(dt):
            raise ValueError("dt must be positive and finite.")

        error = setpoint - measurement
        p_term = pid.kp * error

        candidate_integral = pid.integral + error * dt
        min_integral, max_integral = pid.integral_limits

        if min_integral is not None:
            candidate_integral = max(min_integral, candidate_integral)
        if max_integral is not None:
            candidate_integral = min(max_integral, candidate_integral)

        candidate_i_term = pid.ki * candidate_integral

        if pid.previous_error is None:
            d_term = 0.0
        else:
            d_term = pid.kd * (error - pid.previous_error) / dt

        candidate_output = p_term + candidate_i_term + d_term
        min_output, max_output = pid.output_limits
        saturated_output = candidate_output

        if min_output is not None:
            saturated_output = max(min_output, saturated_output)
        if max_output is not None:
            saturated_output = min(max_output, saturated_output)

        pushes_further_into_saturation = (
            candidate_output != saturated_output
            and (
                (candidate_output > saturated_output and error > 0)
                or
                (candidate_output < saturated_output and error < 0)
            )
        )

        accepted_integral = (
            pid.integral if pushes_further_into_saturation
            else candidate_integral
        )

        output = p_term + pid.ki * accepted_integral + d_term
        if min_output is not None:
            output = max(min_output, output)
        if max_output is not None:
            output = min(max_output, output)

        return output

    def _preview_angular_acceleration(
        self,
        target_angle,
        estimated_state,
        dt,
    ):
        controller = self.attitude_controller

        angle_error = self._wrap(target_angle - estimated_state.theta)

        desired_omega = self._preview_pid(
            controller.angle_pid,
            setpoint=angle_error,
            measurement=0.0,
            dt=dt,
        )

        desired_alpha = self._preview_pid(
            controller.rate_pid,
            setpoint=desired_omega,
            measurement=estimated_state.omega,
            dt=dt,
        )

        return desired_alpha

    def allocate(
        self,
        desired_thrust_angle,
        estimated_state,
        thrust,
        moment_of_inertia,
        dt,
    ):
        values = (
            desired_thrust_angle,
            estimated_state.theta,
            estimated_state.omega,
            thrust,
            moment_of_inertia,
            dt,
        )
        if not all(math.isfinite(v) for v in values):
            raise ValueError("All allocation inputs must be finite.")
        if thrust < 0:
            raise ValueError("Thrust cannot be negative.")
        if moment_of_inertia <= 0:
            raise ValueError("Moment of inertia must be positive.")
        if dt <= 0:
            raise ValueError("dt must be positive.")

        desired_angle = self._wrap(desired_thrust_angle)
        current_theta = estimated_state.theta

        # With no engine thrust, gimbal has no translational or torque
        # authority. Keep it neutral and request the closest legal body angle.
        if thrust <= 1e-12:
            body_target = self._clamp(
                desired_angle,
                -self.max_tilt_angle,
                self.max_tilt_angle,
            )
            alpha = self._preview_angular_acceleration(
                body_target, estimated_state, dt
            )
            result = self._build_result(
                desired_angle, body_target, 0.0, thrust,
                moment_of_inertia,
                alpha,
                abs(moment_of_inertia * alpha) <= self.max_rcs_torque + 1e-9,
            )
            result["body_attitude_error"] = self._wrap(
                body_target - current_theta
            )
            result["within_rcs_reserve"] = (
                abs(moment_of_inertia * alpha)
                <= self.max_rcs_torque
                * (1.0 - self.rcs_torque_reserve_fraction) + 1e-9
            )
            result["rcs_torque_reserve_fraction"] = self.rcs_torque_reserve_fraction
            result["reserved_rcs_torque_limit"] = (
                self.max_rcs_torque * (1.0 - self.rcs_torque_reserve_fraction)
            )
            result["rcs_torque_utilization"] = (
                abs(moment_of_inertia * alpha) / self.max_rcs_torque
                if self.max_rcs_torque > 0 else 0.0
            )
            self.last_result = result
            return result

        best_reserved = None
        best_physical = None
        best_any = None

        reserved_torque_limit = (
            self.max_rcs_torque
            * (1.0 - self.rcs_torque_reserve_fraction)
        )

        for index in range(self.search_samples):
            fraction = index / (self.search_samples - 1)
            gimbal = (
                -self.max_gimbal_angle
                + 2.0 * self.max_gimbal_angle * fraction
            )

            body_target = self._clamp(
                desired_angle - gimbal,
                -self.max_tilt_angle,
                self.max_tilt_angle,
            )

            # The engine applies thrust using the spacecraft's CURRENT
            # attitude during this physics step, not the requested future
            # body attitude. Evaluate that real, immediate thrust direction.
            desired_alpha = self._preview_angular_acceleration(
                body_target, estimated_state, dt
            )

            current_thrust_angle = current_theta + gimbal
            current_thrust_angle_error = self._wrap(
                current_thrust_angle - desired_angle
            )

            # Also estimate the body attitude at the end of this timestep.
            # This is a short-horizon prediction, not an assumption that the
            # body has instantly reached body_target.
            predicted_theta = (
                current_theta
                + estimated_state.omega * dt
                + 0.5 * desired_alpha * dt * dt
            )
            predicted_thrust_angle = predicted_theta + gimbal
            predicted_thrust_angle_error = self._wrap(
                predicted_thrust_angle - desired_angle
            )

            # Immediate thrust-vector alignment is the primary objective.
            # The end-of-step prediction is a secondary continuity term.
            thrust_vector_cost = (
                current_thrust_angle_error ** 2
                + 0.25 * predicted_thrust_angle_error ** 2
            )

            engine_torque = (
                -self.engine_arm * thrust * math.sin(gimbal)
            )
            desired_total_torque = (
                moment_of_inertia * desired_alpha
            )
            required_rcs_torque = (
                desired_total_torque - engine_torque
            )
            torque_excess = max(
                0.0,
                abs(required_rcs_torque) - self.max_rcs_torque,
            )
            physically_feasible = torque_excess <= 1e-9
            within_reserve = (
                abs(required_rcs_torque) <= reserved_torque_limit + 1e-9
            )

            body_rotation_error = abs(
                self._wrap(body_target - current_theta)
            )

            # Preserve the requested thrust vector as the primary objective.
            # Among equivalent thrust-vector solutions, prefer less body
            # rotation. The tiny gimbal penalty makes ties deterministic.
            score = (
                1_000_000.0 * thrust_vector_cost
                + body_rotation_error ** 2
                + 1e-6 * gimbal ** 2
            )

            candidate = {
                "score": score,
                "thrust_vector_cost": thrust_vector_cost,
                "desired_body_attitude": body_target,
                "commanded_gimbal": gimbal,
                "desired_angular_acceleration": desired_alpha,
                "engine_torque": engine_torque,
                "desired_total_torque": desired_total_torque,
                "required_rcs_torque": required_rcs_torque,
                "torque_excess": torque_excess,
                "feasible": physically_feasible,
                "within_rcs_reserve": within_reserve,
                "achieved_thrust_angle": current_thrust_angle,
                "thrust_angle_error": current_thrust_angle_error,
                "predicted_body_attitude": predicted_theta,
                "predicted_thrust_angle": predicted_thrust_angle,
                "predicted_thrust_angle_error": predicted_thrust_angle_error,
                "geometric_target_thrust_angle": body_target + gimbal,
            }

            if best_any is None:
                best_any = candidate
            else:
                # If no feasible point exists, minimize torque violation
                # first, then thrust-vector error and body rotation.
                candidate_fallback_score = (
                    torque_excess ** 2
                    + 1_000_000.0 * thrust_vector_cost
                    + body_rotation_error ** 2
                    + 1e-6 * gimbal ** 2
                )
                best_fallback_score = (
                    best_any["torque_excess"] ** 2
                    + 1_000_000.0 * best_any["thrust_vector_cost"]
                    + abs(self._wrap(
                        best_any["desired_body_attitude"] - current_theta
                    )) ** 2
                    + 1e-6 * best_any["commanded_gimbal"] ** 2
                )
                if candidate_fallback_score < best_fallback_score:
                    best_any = candidate

            if physically_feasible and (
                best_physical is None or score < best_physical["score"]
            ):
                best_physical = candidate

            if within_reserve and (
                best_reserved is None or score < best_reserved["score"]
            ):
                best_reserved = candidate

        # Prefer a candidate that leaves explicit RCS headroom. If the
        # requested thrust vector/controller state makes that impossible,
        # fall back to any physically feasible candidate before accepting
        # a physically infeasible one.
        selected = (
            best_reserved
            if best_reserved is not None
            else best_physical
            if best_physical is not None
            else best_any
        )

        result = {
            "desired_thrust_angle": desired_angle,
            "desired_body_attitude": selected["desired_body_attitude"],
            "requested_gimbal": self._clamp(
                desired_angle - selected["desired_body_attitude"],
                -self.max_gimbal_angle,
                self.max_gimbal_angle,
            ),
            "commanded_gimbal": selected["commanded_gimbal"],
            "desired_angular_acceleration":
                selected["desired_angular_acceleration"],
            "engine_torque": selected["engine_torque"],
            "desired_total_torque": selected["desired_total_torque"],
            "required_rcs_torque": selected["required_rcs_torque"],
            "feasible": selected["feasible"],
            "within_rcs_reserve": selected["within_rcs_reserve"],
            "rcs_torque_reserve_fraction": self.rcs_torque_reserve_fraction,
            "reserved_rcs_torque_limit": reserved_torque_limit,
            "rcs_torque_utilization": (
                abs(selected["required_rcs_torque"]) / self.max_rcs_torque
                if self.max_rcs_torque > 0 else 0.0
            ),
            "rcs_within_limits": (
                abs(selected["required_rcs_torque"])
                <= self.max_rcs_torque + 1e-9
            ),
            "achieved_thrust_angle": selected["achieved_thrust_angle"],
            "thrust_angle_error": selected["thrust_angle_error"],
            "predicted_body_attitude": selected["predicted_body_attitude"],
            "predicted_thrust_angle": selected["predicted_thrust_angle"],
            "predicted_thrust_angle_error":
                selected["predicted_thrust_angle_error"],
            "geometric_target_thrust_angle":
                selected["geometric_target_thrust_angle"],
            "body_attitude_error": self._wrap(
                selected["desired_body_attitude"] - current_theta
            ),
            "search_samples": self.search_samples,
        }

        self.last_result = result
        return result

    def _build_result(
        self,
        desired_angle,
        body_target,
        gimbal,
        thrust,
        inertia,
        alpha,
        feasible,
    ):
        engine_torque = -self.engine_arm * thrust * math.sin(gimbal)
        desired_total_torque = inertia * alpha
        required_rcs_torque = desired_total_torque - engine_torque

        return {
            "desired_thrust_angle": desired_angle,
            "desired_body_attitude": body_target,
            "requested_gimbal": 0.0,
            "commanded_gimbal": gimbal,
            "desired_angular_acceleration": alpha,
            "engine_torque": engine_torque,
            "desired_total_torque": desired_total_torque,
            "required_rcs_torque": required_rcs_torque,
            "feasible": feasible,
            "rcs_within_limits": (
                abs(required_rcs_torque) <= self.max_rcs_torque + 1e-9
            ),
            "within_rcs_reserve": (
                abs(required_rcs_torque)
                <= self.max_rcs_torque
                * (1.0 - self.rcs_torque_reserve_fraction) + 1e-9
            ),
            "rcs_torque_reserve_fraction": self.rcs_torque_reserve_fraction,
            "reserved_rcs_torque_limit": (
                self.max_rcs_torque * (1.0 - self.rcs_torque_reserve_fraction)
            ),
            "rcs_torque_utilization": (
                abs(required_rcs_torque) / self.max_rcs_torque
                if self.max_rcs_torque > 0 else 0.0
            ),
            "achieved_thrust_angle": body_target + gimbal,
            "thrust_angle_error": self._wrap(
                body_target + gimbal - desired_angle
            ),
            "body_attitude_error": self._wrap(
                body_target - 0.0
            ),
            "search_samples": 1,
        }

    def reset(self):
        self.last_result = None
