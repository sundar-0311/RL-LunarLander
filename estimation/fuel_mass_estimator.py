import math


class FuelMassEstimator:
    """
    Estimates remaining fuel and spacecraft mass.

    Uses commanded throttle and the known propulsion model.
    Does not access the actual SpacecraftState.
    """

    def __init__(self, config, initial_fuel=None):

        if initial_fuel is None:
            initial_fuel = config.initial_fuel

        if not math.isfinite(initial_fuel):
            raise ValueError("Initial fuel must be finite.")

        if not 0 <= initial_fuel <= config.initial_fuel:
            raise ValueError("Invalid initial fuel estimate.")

        self.config = config
        self.initial_fuel = initial_fuel
        self.estimated_fuel = initial_fuel
        self.estimated_mass = config.dry_mass + initial_fuel
        self.elapsed_time = 0.0

    def update(self, throttle, dt=None):

        if dt is None:
            dt = self.config.dt

        if not math.isfinite(throttle):
            raise ValueError("Throttle must be finite.")

        if not 0.0 <= throttle <= 1.0:
            raise ValueError("Throttle must be between 0 and 1.")

        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("Timestep must be positive and finite.")

        # Calculate requested fuel consumption.
        requested_consumption = (
            self.config.fuel_consumption_rate
            * throttle
            * dt
        )

        # Fuel consumption cannot exceed remaining fuel.
        fuel_consumed = min(
            requested_consumption,
            self.estimated_fuel
        )

        # Update estimated fuel.
        self.estimated_fuel -= fuel_consumed

        # Prevent tiny floating-point negative values.
        self.estimated_fuel = max(0.0, self.estimated_fuel)

        # Update estimated spacecraft mass.
        self.estimated_mass = (
            self.config.dry_mass + self.estimated_fuel
        )

        self.elapsed_time += dt

        return {
            "estimated_fuel": self.estimated_fuel,
            "estimated_mass": self.estimated_mass,
            "fuel_consumed": fuel_consumed,
            "requested_consumption": requested_consumption,
            "elapsed_time": self.elapsed_time
        }

    def reset(self):

        self.estimated_fuel = self.initial_fuel

        self.estimated_mass = (
            self.config.dry_mass + self.initial_fuel
        )

        self.elapsed_time = 0.0