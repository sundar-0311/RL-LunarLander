import sys
from pathlib import Path
import math

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.landing_gear import (
    calculate_tangential_friction_impulse,
    apply_tangential_friction_impulse
)

from physics.rotation import calculate_moment_of_inertia


config = SpacecraftConfig()

mass = 1000.0

inertia = 1666.6666666666667

contact_point = [1.0, 98.0]

friction_coefficient = 0.6


def create_state(vx, vy, omega=0.0):

    return SpacecraftState(
        x=0.0,
        y=100.0,
        vx=vx,
        vy=vy,
        theta=0.0,
        omega=omega,
        fuel=config.initial_fuel,
        time=0.0
    )


print("=" * 60)
print("TANGENTIAL FRICTION IMPULSE TEST")
print("=" * 60)


# TEST 1: Friction opposes positive horizontal motion

state = create_state(2.0, -3.0)

result = calculate_tangential_friction_impulse(
    [2.0, 0.0],
    contact_point,
    state,
    mass,
    inertia,
    normal_impulse=2000.0,
    friction_coefficient=0.6
)

assert result["tangential_impulse"] < 0

print("TEST 1 PASSED: Friction opposes positive motion")


# TEST 2: Friction opposes negative horizontal motion

result = calculate_tangential_friction_impulse(
    [-2.0, 0.0],
    contact_point,
    state,
    mass,
    inertia,
    normal_impulse=2000.0,
    friction_coefficient=0.6
)

assert result["tangential_impulse"] > 0

print("TEST 2 PASSED: Friction opposes negative motion")


# TEST 3: Coulomb friction limit

result = calculate_tangential_friction_impulse(
    [10.0, 0.0],
    contact_point,
    state,
    mass,
    inertia,
    normal_impulse=100.0,
    friction_coefficient=0.6
)

assert math.isclose(
    abs(result["tangential_impulse"]),
    60.0,
    rel_tol=1e-9
)

assert result["friction_limited"] is True

print("TEST 3 PASSED: Coulomb friction limit")


# TEST 4: No normal impulse means no friction

result = calculate_tangential_friction_impulse(
    [2.0, 0.0],
    contact_point,
    state,
    mass,
    inertia,
    normal_impulse=0.0,
    friction_coefficient=0.6
)

assert result["tangential_impulse"] == 0.0

print("TEST 4 PASSED: No friction without normal impulse")


# TEST 5: Zero horizontal velocity

result = calculate_tangential_friction_impulse(
    [0.0, 0.0],
    contact_point,
    state,
    mass,
    inertia,
    normal_impulse=2000.0,
    friction_coefficient=0.6
)

assert result["tangential_impulse"] == 0.0

print("TEST 5 PASSED: Zero horizontal velocity")


# TEST 6: Apply friction impulse

state = create_state(2.0, -3.0)

result = apply_tangential_friction_impulse(
    state,
    contact_point,
    tangential_impulse=-500.0,
    mass=mass,
    moment_of_inertia=inertia
)

assert state.vx < 2.0

assert state.omega > 0.0

print("TEST 6 PASSED: Horizontal and angular velocity updated")


# TEST 7: Vertical velocity remains unchanged

assert math.isclose(
    state.vy,
    -3.0,
    abs_tol=1e-12
)

print("TEST 7 PASSED: Vertical velocity preserved")


# TEST 8: Invalid friction coefficient

try:

    calculate_tangential_friction_impulse(
        [2.0, 0.0],
        contact_point,
        state,
        mass,
        inertia,
        normal_impulse=100.0,
        friction_coefficient=-0.5
    )

    raise AssertionError("Invalid friction coefficient accepted")

except ValueError:

    print("TEST 8 PASSED: Invalid friction coefficient rejected")


# DISPLAY RESULTS

print("\nFRICTION DETAILS")

print("Mass:", mass, "kg")

print("Moment of inertia:", inertia, "kg.m²")

print("Friction coefficient:", friction_coefficient)

print("Final horizontal velocity:", state.vx, "m/s")

print("Final angular velocity:", state.omega, "rad/s")


print("\n" + "=" * 60)
print("ALL FRICTION IMPULSE TESTS PASSED")
print("=" * 60)