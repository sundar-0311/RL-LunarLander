import sys
from pathlib import Path
import math

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.landing_gear import (
    calculate_normal_collision_impulse
)


config = SpacecraftConfig()

state = SpacecraftState(
    x=0.0,
    y=100.0,
    vx=0.0,
    vy=-3.0,
    theta=0.0,
    omega=0.0,
    fuel=config.initial_fuel,
    time=0.0
)

mass = state.get_mass(config)

moment_of_inertia = 1666.6666667

restitution = 0.1


print("=" * 60)
print("NORMAL COLLISION IMPULSE TEST")
print("=" * 60)


# TEST 1: Downward impact

contact_point = [1.0, 98.0]
contact_velocity = [0.0, -3.0]

result = calculate_normal_collision_impulse(
    contact_velocity,
    contact_point,
    state,
    mass,
    moment_of_inertia,
    restitution
)

assert result["normal_impulse"] > 0
assert result["approaching"] is True

print("TEST 1 PASSED: Downward impact generates impulse")


# TEST 2: Stationary contact

result = calculate_normal_collision_impulse(
    [0.0, 0.0],
    contact_point,
    state,
    mass,
    moment_of_inertia,
    restitution
)

assert result["normal_impulse"] == 0.0

print("TEST 2 PASSED: Stationary contact generates no impulse")


# TEST 3: Separating contact

result = calculate_normal_collision_impulse(
    [0.0, 2.0],
    contact_point,
    state,
    mass,
    moment_of_inertia,
    restitution
)

assert result["normal_impulse"] == 0.0

print("TEST 3 PASSED: Separating contact generates no impulse")


# TEST 4: Zero restitution

result_zero = calculate_normal_collision_impulse(
    [0.0, -3.0],
    contact_point,
    state,
    mass,
    moment_of_inertia,
    restitution=0.0
)

assert result_zero["normal_impulse"] > 0

print("TEST 4 PASSED: Zero restitution")


# TEST 5: Perfect restitution

result_perfect = calculate_normal_collision_impulse(
    [0.0, -3.0],
    contact_point,
    state,
    mass,
    moment_of_inertia,
    restitution=1.0
)

assert math.isclose(
    result_perfect["normal_impulse"],
    2 * result_zero["normal_impulse"],
    rel_tol=1e-9
)

print("TEST 5 PASSED: Perfect restitution")


# TEST 6: Invalid restitution

try:
    calculate_normal_collision_impulse(
        [0.0, -3.0],
        contact_point,
        state,
        mass,
        moment_of_inertia,
        restitution=1.5
    )

    raise AssertionError("Invalid restitution was accepted")

except ValueError:
    print("TEST 6 PASSED: Invalid restitution rejected")


# DISPLAY RESULTS

print("\nCOLLISION DETAILS")
print("Mass:", mass, "kg")
print("Moment of inertia:", moment_of_inertia, "kg.m²")
print("Restitution:", restitution)
print("Normal velocity:", -3.0, "m/s")
print(
    "Normal impulse:",
    result_zero["normal_impulse"],
    "N.s"
)
print(
    "Effective mass:",
    result_zero["effective_mass"],
    "kg"
)

print("\n" + "=" * 60)
print("ALL COLLISION IMPULSE TESTS PASSED")
print("=" * 60)