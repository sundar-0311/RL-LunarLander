from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig

from physics.rotation import (
    calculate_moment_of_inertia,
    update_rotation
)

import math


config = SpacecraftConfig()

print("=" * 50)
print("ROTATIONAL PHYSICS TEST")
print("=" * 50)


# ==========================================
# TEST 1: MOMENT OF INERTIA
# ==========================================

print("\nTEST 1: MOMENT OF INERTIA")

state = SpacecraftState(fuel=200)

inertia = calculate_moment_of_inertia(
    state,
    config
)

print("Expected inertia: 1666.6667")
print("Actual inertia:", inertia)

assert math.isclose(
    inertia,
    1666.6666666667,
    rel_tol=1e-6
)

print("TEST 1 PASSED")


# ==========================================
# TEST 2: POSITIVE TORQUE
# ==========================================

print("\nTEST 2: POSITIVE TORQUE")

state = SpacecraftState(fuel=200)

result = update_rotation(
    state,
    config,
    torque=100
)

print("Torque:", result["torque"])
print("Angular acceleration:", result["angular_acceleration"])
print("Angular velocity:", state.omega)
print("Orientation:", state.theta)

expected_alpha = 100 / inertia
expected_omega = expected_alpha * config.dt
expected_theta = expected_omega * config.dt

assert math.isclose(
    state.omega,
    expected_omega
)

assert math.isclose(
    state.theta,
    expected_theta
)

print("TEST 2 PASSED")


# ==========================================
# TEST 3: NEGATIVE TORQUE
# ==========================================

print("\nTEST 3: NEGATIVE TORQUE")

state = SpacecraftState(fuel=200)

result = update_rotation(
    state,
    config,
    torque=-100
)

print("Angular acceleration:", result["angular_acceleration"])
print("Angular velocity:", state.omega)
print("Orientation:", state.theta)

assert state.omega < 0
assert state.theta < 0

print("TEST 3 PASSED")


# ==========================================
# TEST 4: ZERO TORQUE
# ==========================================

print("\nTEST 4: ZERO TORQUE")

state = SpacecraftState(
    fuel=200,
    theta=0.2,
    omega=0.1
)

initial_theta = state.theta
initial_omega = state.omega

result = update_rotation(
    state,
    config,
    torque=0
)

print("Initial angular velocity:", initial_omega)
print("Final angular velocity:", state.omega)

print("Initial orientation:", initial_theta)
print("Final orientation:", state.theta)

assert math.isclose(state.omega, initial_omega)

assert math.isclose(
    state.theta,
    initial_theta + initial_omega * config.dt
)

print("TEST 4 PASSED")


# ==========================================
# TEST 5: CHANGING MASS
# ==========================================

print("\nTEST 5: CHANGING MASS")

state = SpacecraftState(fuel=200)

initial_inertia = calculate_moment_of_inertia(
    state,
    config
)

state.fuel = 100

reduced_inertia = calculate_moment_of_inertia(
    state,
    config
)

print("Initial inertia:", initial_inertia)
print("Reduced inertia:", reduced_inertia)

assert reduced_inertia < initial_inertia

print("TEST 5 PASSED")


# ==========================================
# TEST 6: INVALID TORQUE
# ==========================================

print("\nTEST 6: INVALID TORQUE")

state = SpacecraftState(fuel=200)

try:
    update_rotation(
        state,
        config,
        torque=float("nan")
    )

    print("FAILED: Invalid torque accepted")

except ValueError:
    print("PASSED: Invalid torque rejected")


print("\n" + "=" * 50)
print("ROTATIONAL TESTS COMPLETED")
print("=" * 50)