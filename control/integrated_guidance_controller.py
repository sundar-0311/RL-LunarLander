import math


class IntegratedGuidanceController:
    """
    Integrates horizontal and vertical guidance,
    thrust allocation, and desired attitude generation.

    All spacecraft feedback comes from EstimatedState.

    Coordinate convention:
        +X = right
        +Y = up
        Positive theta = clockwise.
    """

    def __init__(
        self,
        altitude_controller,
        vertical_velocity_controller,
        horizontal_position_controller,
        horizontal_velocity_controller,
        thrust_vector_allocator,
        desired_attitude_controller,
        horizontal_braking_guidance=None
    ):

        controllers = {
            "altitude_controller": altitude_controller,
            "vertical_velocity_controller": vertical_velocity_controller,
            "horizontal_position_controller": horizontal_position_controller,
            "horizontal_velocity_controller": horizontal_velocity_controller,
            "thrust_vector_allocator": thrust_vector_allocator,
            "desired_attitude_controller": desired_attitude_controller
        }

        for name, controller in controllers.items():
            if controller is None:
                raise ValueError(f"{name} cannot be None.")

        self.altitude_controller = altitude_controller
        self.vertical_velocity_controller = vertical_velocity_controller

        self.horizontal_position_controller = (
            horizontal_position_controller
        )

        self.horizontal_velocity_controller = (
            horizontal_velocity_controller
        )

        self.thrust_vector_allocator = thrust_vector_allocator
        self.desired_attitude_controller = desired_attitude_controller

        self.horizontal_braking_guidance = horizontal_braking_guidance

        self.last_result = None

    def update(
        self,
        target_x,
        target_altitude,
        estimated_state,
        estimated_mass,
        dt,
        ground_y=0.0
    ):

        # =====================================
        # STEP 1: INPUT VALIDATION
        # =====================================

        values = [
            target_x,
            target_altitude,
            estimated_mass,
            dt,
            ground_y
        ]

        if not all(math.isfinite(value) for value in values):
            raise ValueError("All numerical inputs must be finite.")

        if estimated_state is None:
            raise ValueError("Estimated state cannot be None.")

        state_values = [
            estimated_state.x,
            estimated_state.y,
            estimated_state.vx,
            estimated_state.vy,
            estimated_state.theta,
            estimated_state.omega
        ]

        if not all(math.isfinite(value) for value in state_values):
            raise ValueError("Estimated state contains invalid values.")

        if estimated_mass <= 0:
            raise ValueError("Estimated mass must be positive.")

        if dt <= 0:
            raise ValueError("Timestep must be positive.")

        # =====================================
        # STEP 2: HORIZONTAL POSITION GUIDANCE
        # =====================================

        position_velocity = (
            self.horizontal_position_controller.update(
                target_position=target_x,
                estimated_state=estimated_state,
                dt=dt
            )
        )

        # =====================================
        # STEP 2.1: HORIZONTAL BRAKING GUIDANCE
        # =====================================

        if self.horizontal_braking_guidance is not None:

            safe_velocity = self.horizontal_braking_guidance.update(
                target_position=target_x,
                estimated_state=estimated_state
            )

            distance_to_target = target_x - estimated_state.x

            if abs(distance_to_target) < 1e-9:

                desired_horizontal_velocity = 0.0

            else:

                direction = (
                    1.0 if distance_to_target > 0 else -1.0
                )

                # Prevent movement away from the target.

                velocity_toward_target = max(
                    0.0,
                    direction * position_velocity
                )

                desired_horizontal_velocity = (
                    direction * min(
                        velocity_toward_target,
                        abs(safe_velocity)
                    )
                )

        else:

            safe_velocity = position_velocity
            desired_horizontal_velocity = position_velocity

        # =====================================
        # STEP 3: HORIZONTAL VELOCITY CONTROL
        # =====================================

        desired_horizontal_acceleration = (
            self.horizontal_velocity_controller.update(
                target_velocity=desired_horizontal_velocity,
                estimated_state=estimated_state,
                dt=dt
            )
        )

        # =====================================
        # STEP 4: ALTITUDE GUIDANCE
        # =====================================

        desired_vertical_velocity = (
            self.altitude_controller.update(
                target_altitude=target_altitude,
                estimated_state=estimated_state,
                dt=dt,
                ground_y=ground_y
            )
        )

        # =====================================
        # STEP 5: VERTICAL VELOCITY CONTROL
        # =====================================

        desired_vertical_acceleration = (
            self.vertical_velocity_controller.update(
                target_velocity=desired_vertical_velocity,
                estimated_state=estimated_state,
                dt=dt
            )
        )

        # =====================================
        # STEP 6: THRUST VECTOR ALLOCATION
        # =====================================

        allocation = self.thrust_vector_allocator.update(
            desired_horizontal_acceleration=(
                desired_horizontal_acceleration
            ),
            desired_vertical_acceleration=(
                desired_vertical_acceleration
            ),
            estimated_state=estimated_state,
            estimated_mass=estimated_mass
        )

        # =====================================
        # STEP 7: DESIRED ATTITUDE GENERATION
        # =====================================

        attitude = self.desired_attitude_controller.update(
            desired_thrust_angle=(
                allocation["requested_thrust_angle"]
            ),
            estimated_state=estimated_state
        )

        # =====================================
        # STEP 8: COLLECT RESULTS
        # =====================================

        result = {

            "guidance": {

                "target_x": target_x,
                "target_altitude": target_altitude,

                "position_controller_velocity": position_velocity,

                "safe_horizontal_velocity": safe_velocity,

                "desired_horizontal_velocity": (
                    desired_horizontal_velocity
                ),

                "desired_vertical_velocity": (
                    desired_vertical_velocity
                ),

                "desired_horizontal_acceleration": (
                    desired_horizontal_acceleration
                ),

                "desired_vertical_acceleration": (
                    desired_vertical_acceleration
                )
            },

            "allocation": allocation,

            "attitude": attitude,

            "commands": {

                "throttle": allocation["throttle"],

                "gimbal_angle": allocation["gimbal_angle"],

                "desired_attitude": (
                    attitude["desired_attitude"]
                )
            },

            "diagnostics": {

                "thrust_saturated": (
                    allocation["thrust_saturated"]
                ),

                "gimbal_saturated": (
                    allocation["gimbal_saturated"]
                ),

                "attitude_saturated": (
                    attitude["attitude_saturated"]
                )
            }
        }

        self.last_result = result

        return result

    def reset(self):

        self.altitude_controller.reset()
        self.vertical_velocity_controller.reset()

        self.horizontal_position_controller.reset()
        self.horizontal_velocity_controller.reset()

        self.thrust_vector_allocator.reset()
        self.desired_attitude_controller.reset()

        self.last_result = None