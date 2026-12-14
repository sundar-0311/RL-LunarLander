from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from physics.integrator import simulation_step

import math


config = SpacecraftConfig()

print("=" * 55)
print("SPACECRAFT PHYSICS INTEGRATION TEST")
print("=" * 55)


# ==========================================
# TEST 1: FULL THROTTLE VERTICAL ASCENT
# ==========================================

print("\nTEST 1: FULL THROTTLE VERTICAL ASCENT")

state = SpacecraftState(fuel=200)

result = simulation_step(
    state, config,
    throttle=1.0,
    thrust_angle=0.0
)

print("Initial mass:", result["initial_mass"])
print("Final mass:", result["final_mass"])
print("Thrust:", result["thrust"])
print("Fuel consumed:", result["fuel_consumed"])
print("Remaining fuel:", result["remaining_fuel"])
print("Vertical velocity:", state.vy)
print("Altitude:", state.y)
print("Simulation time:", state.time)

assert math.isclose(result["thrust"], 2000)
assert math.isclose(result["fuel_consumed"], 0.1)
assert math.isclose(result["final_mass"], 999.9)
assert math.isclose(state.time, 0.02)

print("TEST 1 PASSED")


# ==========================================
# TEST 2: HALF THROTTLE
# ==========================================

print("\nTEST 2: HALF THROTTLE")

state = SpacecraftState(fuel=200)

result = simulation_step(
    state, config,
    throttle=0.5,
    thrust_angle=0.0
)

print("Thrust:", result["thrust"])
print("Fuel consumed:", result["fuel_consumed"])
print("Remaining fuel:", result["remaining_fuel"])
print("Vertical acceleration:", result["burn_diagnostics"]["ay"])

assert math.isclose(result["thrust"], 1000)
assert math.isclose(result["fuel_consumed"], 0.05)
assert math.isclose(result["remaining_fuel"], 199.95)

print("TEST 2 PASSED")


# ==========================================
# TEST 3: ENGINE OFF
# ==========================================

print("\nTEST 3: ENGINE OFF")

state = SpacecraftState(fuel=200)

result = simulation_step(
    state, config,
    throttle=0.0,
    thrust_angle=0.0
)

print("Thrust:", result["thrust"])
print("Fuel consumed:", result["fuel_consumed"])
print("Remaining fuel:", result["remaining_fuel"])
print("Vertical velocity:", state.vy)
print("Altitude:", state.y)

assert result["thrust"] == 0
assert result["fuel_consumed"] == 0
assert math.isclose(state.vy, -1.62 * config.dt)

print("TEST 3 PASSED")


# ==========================================
# TEST 4: LOW FUEL EXHAUSTION
# ==========================================

print("\nTEST 4: LOW FUEL EXHAUSTION")

state = SpacecraftState(fuel=0.05)

result = simulation_step(
    state, config,
    throttle=1.0,
    thrust_angle=0.0
)

print("Initial mass:", result["initial_mass"])
print("Final mass:", result["final_mass"])
print("Fuel consumed:", result["fuel_consumed"])
print("Remaining fuel:", result["remaining_fuel"])
print("Burn duration:", result["burn_time"])
print("Coast duration:", result["coast_time"])
print("Vertical velocity:", state.vy)
print("Altitude:", state.y)

assert math.isclose(result["fuel_consumed"], 0.05)
assert math.isclose(result["burn_time"], 0.01)
assert math.isclose(result["coast_time"], 0.01)
assert math.isclose(result["final_mass"], 800)
assert math.isclose(state.time, 0.02)

print("TEST 4 PASSED")

# ==========================================
# TEST 5: HORIZONTAL THRUST
# ==========================================

print("\nTEST 5: HORIZONTAL THRUST")

# Rotate spacecraft 90 degrees clockwise
state = SpacecraftState(
    fuel=200,
    theta=math.pi / 2
)

result = simulation_step(
    state,
    config,
    throttle=1.0,
    gimbal_angle=0.0
)

print("Horizontal thrust:", result["burn_diagnostics"]["thrust_x"])
print("Horizontal velocity:", state.vx)
print("Horizontal position:", state.x)

assert math.isclose(
    result["burn_diagnostics"]["thrust_x"],
    2000,
    abs_tol=1e-6
)

assert state.vx > 0
assert state.x > 0

print("TEST 5 PASSED")

# ==========================================
# TEST 6: INVALID THROTTLE
# ==========================================

print("\nTEST 6: INVALID THROTTLE")

state = SpacecraftState(fuel=200)

try:
    simulation_step(state, config, 1.5, 0.0)
    print("FAILED: Invalid throttle accepted")

except ValueError:
    print("PASSED: Invalid throttle rejected")


# ==========================================
# FINAL RESULT
# ==========================================

print("\n" + "=" * 55)
print("ALL INTEGRATION TESTS COMPLETED")
print("=" * 55)