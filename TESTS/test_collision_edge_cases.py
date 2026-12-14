import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState
from physics.landing_gear import resolve_coupled_collision


config = SpacecraftConfig()


def create_state(vx, vy, omega=0.0):
    return SpacecraftState(
        x=0.0,
        y=100.0,
        vx=vx,
        vy=vy,
        theta=0.0,
        omega=omega,
        fuel=200.0,
        time=0.0
    )


print("=" * 65)
print("COLLISION EDGE CASE TESTS")
print("=" * 65)


# ==========================================================
# TEST 1: HIGH HORIZONTAL VELOCITY
# ==========================================================

print("\nTEST 1: FRICTION-LIMITED COLLISION")

state1 = create_state(vx=20.0, vy=-3.0)

contact1 = np.array([1.0, 98.0])

result1 = resolve_coupled_collision(
    state=state1,
    contact_point=contact1,
    config=config,
    restitution=0.1,
    friction_coefficient=0.6
)

print(f"Initial VX: 20.0 m/s")
print(f"Initial VY: -3.0 m/s")
print(f"Normal impulse: {result1['normal_impulse']:.4f} N.s")
print(f"Tangential impulse: {result1['tangential_impulse']:.4f} N.s")
print(f"Maximum friction: {result1['maximum_friction_impulse']:.4f} N.s")
print(f"Friction limited: {result1['friction_limited']}")

assert result1["collision_occurred"]
assert result1["friction_limited"]

assert np.isclose(
    abs(result1["tangential_impulse"]),
    result1["maximum_friction_impulse"],
    atol=1e-9
)

print("TEST 1 PASSED")


# ==========================================================
# TEST 2: PURE VERTICAL IMPACT
# ==========================================================

print("\nTEST 2: PURE VERTICAL IMPACT")

state2 = create_state(vx=0.0, vy=-3.0)

# Contact directly below the centre of mass.
# This removes normal-to-tangential rotational coupling.

contact2 = np.array([0.0, 98.0])

result2 = resolve_coupled_collision(
    state=state2,
    contact_point=contact2,
    config=config,
    restitution=0.1,
    friction_coefficient=0.6
)

print(f"Normal impulse: {result2['normal_impulse']:.4f} N.s")
print(f"Tangential impulse: {result2['tangential_impulse']:.4f} N.s")
print(f"Final VX: {state2.vx:.6f} m/s")
print(f"Final VY: {state2.vy:.6f} m/s")
print(f"Final contact velocity: {result2['final_contact_velocity']}")

assert result2["collision_occurred"]
assert np.isclose(result2["tangential_impulse"], 0.0, atol=1e-9)
assert np.isclose(
    result2["final_contact_velocity"][1],
    0.3,
    atol=1e-9
)

print("TEST 2 PASSED")


# ==========================================================
# TEST 3: SEPARATING CONTACT
# ==========================================================

print("\nTEST 3: SEPARATING CONTACT")

state3 = create_state(vx=2.0, vy=1.0)

contact3 = np.array([1.0, 98.0])

initial_vx = state3.vx
initial_vy = state3.vy
initial_omega = state3.omega

result3 = resolve_coupled_collision(
    state=state3,
    contact_point=contact3,
    config=config,
    restitution=0.1,
    friction_coefficient=0.6
)

print(f"Collision occurred: {result3['collision_occurred']}")
print(f"Normal impulse: {result3['normal_impulse']}")
print(f"Tangential impulse: {result3['tangential_impulse']}")

assert not result3["collision_occurred"]
assert result3["normal_impulse"] == 0.0
assert result3["tangential_impulse"] == 0.0

assert state3.vx == initial_vx
assert state3.vy == initial_vy
assert state3.omega == initial_omega

print("TEST 3 PASSED")


# ==========================================================
# SUMMARY
# ==========================================================

print("\n" + "=" * 65)
print("ALL COLLISION EDGE CASE TESTS PASSED")
print("=" * 65)