class PIDController:

    def __init__(
        self,
        kp,
        ki,
        kd,
        output_limits=(None, None),
        integral_limits=(None, None)
    ):

        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.output_limits = output_limits
        self.integral_limits = integral_limits

        self.integral = 0.0
        self.previous_error = None

        self.p_term = 0.0
        self.i_term = 0.0
        self.d_term = 0.0

        self.output = 0.0

    def update(self, setpoint, measurement, dt):

        if dt <= 0:
            raise ValueError("dt must be positive")

        error = setpoint - measurement

        # Proportional term
        self.p_term = self.kp * error

        # Integral term
        candidate_integral = self.integral + error * dt

        min_integral, max_integral = self.integral_limits

        if min_integral is not None:
            candidate_integral = max(
                min_integral,
                candidate_integral
            )

        if max_integral is not None:
            candidate_integral = min(
                max_integral,
                candidate_integral
            )

        candidate_i_term = self.ki * candidate_integral

        # Derivative term
        if self.previous_error is None:
            self.d_term = 0.0
        else:
            derivative = (
                error - self.previous_error
            ) / dt

            self.d_term = self.kd * derivative

        # Calculate candidate output
        candidate_output = (
            self.p_term
            + candidate_i_term
            + self.d_term
        )

        min_output, max_output = self.output_limits

        saturated_output = candidate_output

        if min_output is not None:
            saturated_output = max(
                min_output,
                saturated_output
            )

        if max_output is not None:
            saturated_output = min(
                max_output,
                saturated_output
            )

        # Conditional integration anti-windup
        pushes_further_into_saturation = (
            candidate_output != saturated_output
            and (
                (candidate_output > saturated_output and error > 0)
                or
                (candidate_output < saturated_output and error < 0)
            )
        )

        if not pushes_further_into_saturation:
            self.integral = candidate_integral

        self.i_term = self.ki * self.integral

        # Recalculate output using accepted integral
        self.output = (
            self.p_term
            + self.i_term
            + self.d_term
        )

        if min_output is not None:
            self.output = max(min_output, self.output)

        if max_output is not None:
            self.output = min(max_output, self.output)

        self.previous_error = error

        return self.output

    def reset(self):

        self.integral = 0.0
        self.previous_error = None

        self.p_term = 0.0
        self.i_term = 0.0
        self.d_term = 0.0

        self.output = 0.0