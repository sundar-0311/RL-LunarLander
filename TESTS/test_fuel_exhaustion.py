import math

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from physics.integrator import simulation_step


# ==========================================
# CONFIGURATION
# ==========================================

config = SpacecraftConfig()

state = SpacecraftState(
    x=0,
    y=100,
    vx=0,
    vy=0,
    theta=0,
    omega=0,
    fuel=0.05
)

print("=" * 60)
print("FUEL EXHAUSTION VALIDATION")
print("=" * 60)


# ==========================================
# TEST 1: ENGINE WITH LIMITED FUEL
# ==========================================

print("\nTEST 1: ENGINE WITH LIMITED FUEL")

result = simulation_step(
    state,
    config,
    throttle=1.0,
    gimbal_angle=0.0
)

print("Thrust:", result["thrust"])
print("Fuel consumed:", result["fuel_consumed"])
print("Remaining fuel:", state.fuel)
print("Final mass:", state.get_mass(config))

assert math.isclose(state.fuel, 0.0, abs_tol=1e-10)
assert result["thrust"] > 0

print("TEST 1 PASSED")


# ==========================================
# TEST 2: ENGINE AFTER FUEL EXHAUSTION
# ==========================================

print("\nTEST 2: ENGINE AFTER FUEL EXHAUSTION")

previous_velocity = state.vy
previous_altitude = state.y

result = simulation_step(
    state,
    config,
    throttle=1.0,
    gimbal_angle=0.0
)

print("Thrust:", result["thrust"])
print("Remaining fuel:", state.fuel)
print("Vertical velocity:", state.vy)
print("Altitude:", state.y)

assert result["thrust"] == 0
assert state.fuel == 0
assert state.get_mass(config) == config.dry_mass

print("TEST 2 PASSED")


# ==========================================
# TEST 3: GRAVITY AFTER FUEL EXHAUSTION
# ==========================================

print("\nTEST 3: GRAVITY AFTER FUEL EXHAUSTION")

velocity_change = state.vy - previous_velocity

expected_velocity_change = -config.lunar_gravity * config.dt

print("Actual velocity change:", velocity_change)
print("Expected velocity change:", expected_velocity_change)

assert math.isclose(
    velocity_change,
    expected_velocity_change,
    abs_tol=1e-9
)

assert state.y < previous_altitude

print("TEST 3 PASSED")


# ==========================================
# FINAL RESULT
# ==========================================

print("\n" + "=" * 60)
print("ALL FUEL EXHAUSTION TESTS COMPLETED")
print("=" * 60)