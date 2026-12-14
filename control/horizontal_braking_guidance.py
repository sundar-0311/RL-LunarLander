import math


class HorizontalBrakingGuidance:

    def __init__(
        self,
        braking_acceleration: float,
        max_velocity: float
    ):
        if not math.isfinite(braking_acceleration):
            raise ValueError("Braking acceleration must be finite.")

        if not math.isfinite(max_velocity):
            raise ValueError("Maximum velocity must be finite.")

        if braking_acceleration < 0:
            raise ValueError("Braking acceleration cannot be negative.")

        if max_velocity <= 0:
            raise ValueError("Maximum velocity must be positive.")

        self.braking_acceleration = braking_acceleration
        self.max_velocity = max_velocity

    def update(self, target_position, estimated_state):

        current_position = estimated_state.x

        if not math.isfinite(target_position):
            raise ValueError("Target position must be finite.")

        if not math.isfinite(current_position):
            raise ValueError("Estimated position must be finite.")

        distance = target_position - current_position

        if abs(distance) < 1e-9:
            return 0.0

        safe_velocity = math.sqrt(
            2.0 * self.braking_acceleration * abs(distance)
        )

        safe_velocity = min(
            safe_velocity,
            self.max_velocity
        )

        direction = 1.0 if distance > 0 else -1.0

        return direction * safe_velocity