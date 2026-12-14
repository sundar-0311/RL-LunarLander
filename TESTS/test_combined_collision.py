import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState
from physics.landing_gear import resolve_collision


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
print("COMBINED COLLISION RESPONSE TEST")
print("=" * 60)

print("\nINITIAL STATE")
print(f"VX: {state.vx:.4f} m/s")
print(f"VY: {state.vy:.4f} m/s")
print(f"Omega: {state.omega:.4f} rad/s")

result = resolve_collision(
    state=state,
    contact_point=contact_point,
    config=config,
    restitution=0.1,
    friction_coefficient=0.6
)

print("\nCOLLISION RESULTS")
print(f"Normal impulse: {result['normal_impulse']:.4f} N.s")
print(f"Tangential impulse: {result['tangential_impulse']:.4f} N.s")

print("\nFINAL STATE")
print(f"VX: {state.vx:.4f} m/s")
print(f"VY: {state.vy:.4f} m/s")
print(f"Omega: {state.omega:.4f} rad/s")

print("\nFINAL CONTACT VELOCITY")
print(result["final_contact_velocity"])

# --------------------------------
# VALIDATION
# --------------------------------

assert result["normal_impulse"] > 0
assert state.vy > -3.0
assert state.vx < 2.0
assert np.all(np.isfinite(result["final_contact_velocity"]))

print("\nALL COMBINED COLLISION TESTS PASSED")