import sys
from pathlib import Path
import math

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.landing_gear import (
    calculate_normal_collision_impulse,
    apply_normal_collision_impulse
)

from physics.rotation import calculate_moment_of_inertia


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

inertia = calculate_moment_of_inertia(
    state,
    config
)

contact_point = [1.0, 98.0]

print("=" * 60)
print("APPLY COLLISION IMPULSE TEST")
print("=" * 60)


# TEST 1: Calculate collision impulse

contact_velocity = [0.0, -3.0]

collision = calculate_normal_collision_impulse(
    contact_velocity,
    contact_point,
    state,
    mass,
    inertia,
    restitution=0.1
)

impulse = collision["normal_impulse"]

assert impulse > 0

print("TEST 1 PASSED: Collision impulse calculated")


# TEST 2: Apply impulse

result = apply_normal_collision_impulse(
    state,
    contact_point,
    impulse,
    mass,
    inertia
)

assert state.vy > -3.0

print("TEST 2 PASSED: Vertical velocity updated")


# TEST 3: Angular velocity updated

assert state.omega < 0

print("TEST 3 PASSED: Angular velocity updated")


# TEST 4: Horizontal velocity unchanged

assert math.isclose(
    state.vx,
    0.0,
    abs_tol=1e-12
)

print("TEST 4 PASSED: Horizontal velocity preserved")


# TEST 5: Position unchanged

assert math.isclose(state.x, 0.0)
assert math.isclose(state.y, 100.0)

print("TEST 5 PASSED: Position preserved")


# TEST 6: Orientation unchanged

assert math.isclose(state.theta, 0.0)

print("TEST 6 PASSED: Orientation preserved")


# TEST 7: Verify impulse diagnostics

assert math.isclose(
    result["delta_vy"],
    impulse / mass,
    rel_tol=1e-9
)

assert math.isclose(
    result["delta_omega"],
    -impulse / inertia,
    rel_tol=1e-9
)

print("TEST 7 PASSED: Impulse calculations verified")


# DISPLAY RESULTS

print("\nCOLLISION RESPONSE")

print("Mass:", mass, "kg")
print("Moment of inertia:", inertia, "kg.m²")

print("Impulse:", impulse, "N.s")

print("Vertical velocity:", state.vy, "m/s")

print("Angular velocity:", state.omega, "rad/s")

print("\n" + "=" * 60)
print("ALL COLLISION RESPONSE TESTS PASSED")
print("=" * 60)