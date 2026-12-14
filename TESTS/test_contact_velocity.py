import sys
from pathlib import Path
import math
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.landing_gear import (
    calculate_landing_gear,
    calculate_contact_point_velocity
)


config = SpacecraftConfig()


def create_state(vx, vy, omega):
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


print("=" * 55)
print("CONTACT POINT VELOCITY TEST")
print("=" * 55)


# TEST 1: Pure translation

state = create_state(2.0, -3.0, 0.0)

contact_point = np.array([1.0, 98.0])

velocity = calculate_contact_point_velocity(
    contact_point,
    state
)

assert np.allclose(velocity, [2.0, -3.0])

print("TEST 1 PASSED: Pure translational velocity")


# TEST 2: Pure rotation

state = create_state(0.0, 0.0, 0.5)

contact_point = np.array([1.0, 98.0])

velocity = calculate_contact_point_velocity(
    contact_point,
    state
)

assert np.allclose(velocity, [-1.0, -0.5])

print("TEST 2 PASSED: Pure rotational velocity")


# TEST 3: Combined translation and rotation

state = create_state(2.0, -3.0, 0.5)

contact_point = np.array([1.0, 98.0])

velocity = calculate_contact_point_velocity(
    contact_point,
    state
)

assert np.allclose(velocity, [1.0, -3.5])

print("TEST 3 PASSED: Combined contact velocity")


# TEST 4: Actual left landing foot

state = create_state(0.0, -2.0, 0.5)

geometry = calculate_landing_gear(
    state,
    config
)

left_foot = geometry["left_foot_center"]

velocity = calculate_contact_point_velocity(
    left_foot,
    state
)

print("\nLEFT LANDING FOOT")
print("Position:", left_foot)
print("Velocity:", velocity)

assert all(math.isfinite(value) for value in velocity)

print("TEST 4 PASSED: Landing foot velocity calculated")


# TEST 5: Actual right landing foot

right_foot = geometry["right_foot_center"]

velocity = calculate_contact_point_velocity(
    right_foot,
    state
)

print("\nRIGHT LANDING FOOT")
print("Position:", right_foot)
print("Velocity:", velocity)

assert all(math.isfinite(value) for value in velocity)

print("TEST 5 PASSED: Landing foot velocity calculated")


print("\n" + "=" * 55)
print("ALL CONTACT VELOCITY TESTS PASSED")
print("=" * 55)