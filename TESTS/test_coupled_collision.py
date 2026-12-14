import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState
from physics.landing_gear import resolve_coupled_collision


config = SpacecraftConfig()

state = SpacecraftState(
    x=0.0,
    y=100.0,
    vx=2.0,
    vy=-3.0,
    theta=0.0,
    omega=0.0,
    fuel=200.0,
    time=0.0
)

contact_point = np.array([1.0, 98.0])

print("=" * 60)
print("COUPLED COLLISION SOLVER TEST")
print("=" * 60)

result = resolve_coupled_collision(
    state=state,
    contact_point=contact_point,
    config=config,
    restitution=0.1,
    friction_coefficient=0.6
)

print("\nINITIAL CONTACT VELOCITY")
print(result["initial_contact_velocity"])

print("\nIMPULSES")
print(f"Normal: {result['normal_impulse']:.4f} N.s")
print(f"Tangential: {result['tangential_impulse']:.4f} N.s")
print(f"Maximum friction: {result['maximum_friction_impulse']:.4f} N.s")
print(f"Friction limited: {result['friction_limited']}")

print("\nFINAL SPACECRAFT STATE")
print(f"VX: {state.vx:.6f} m/s")
print(f"VY: {state.vy:.6f} m/s")
print(f"Omega: {state.omega:.6f} rad/s")

print("\nFINAL CONTACT VELOCITY")
print(result["final_contact_velocity"])

# --------------------------------
# VALIDATION
# --------------------------------

assert result["collision_occurred"]
assert result["normal_impulse"] >= 0
assert abs(result["tangential_impulse"]) <= (
    result["maximum_friction_impulse"] + 1e-9
)

assert np.all(np.isfinite(result["final_contact_velocity"]))

# Normal contact velocity should satisfy restitution
# when the unconstrained normal impulse is positive.
assert np.isclose(
    result["final_contact_velocity"][1],
    0.3,
    atol=1e-9
)

print("\nALL COUPLED COLLISION TESTS PASSED")