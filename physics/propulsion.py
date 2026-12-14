from math import isfinite


def update_propulsion(state, config, throttle):
    """
    Calculates engine thrust and fuel consumption.

    throttle:
        0.0 = engine off
        1.0 = maximum thrust
    """

    # Validate throttle
    if not isfinite(throttle):
        raise ValueError("Throttle must be finite")

    if not 0.0 <= throttle <= 1.0:
        raise ValueError("Throttle must be between 0 and 1")

    if state.fuel < 0:
        raise ValueError("Fuel cannot be negative")

    # Engine off
    if throttle == 0 or state.fuel == 0:
      return {
          "thrust": 0.0,
          "fuel_consumed": 0.0,
          "remaining_fuel": state.fuel,
          "mass": state.get_mass(config),
          "actual_burn_time": 0.0
      }

    # Calculate requested fuel consumption
    requested_fuel = (
        config.fuel_consumption_rate
        * throttle
        * config.dt
    )

    # Prevent fuel from becoming negative
    fuel_consumed = min(requested_fuel, state.fuel)

    # Calculate actual burn duration
    actual_burn_time = (
        fuel_consumed
        / (config.fuel_consumption_rate * throttle)
    )

    # Calculate thrust
    thrust = config.max_thrust * throttle

    # Update fuel
    state.fuel -= fuel_consumed

    # Avoid tiny floating-point negative values
    state.fuel = max(0.0, state.fuel)

    return {
        "thrust": thrust,
        "fuel_consumed": fuel_consumed,
        "remaining_fuel": state.fuel,
        "mass": state.get_mass(config),
        "actual_burn_time": actual_burn_time
    }