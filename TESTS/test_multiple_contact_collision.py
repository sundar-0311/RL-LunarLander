import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
import numpy as np

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.landing_gear import (
    calculate_landing_gear,
    resolve_multiple_contact_collision
)


# =====================================
# 1. CONFIGURATION
# =====================================

config = SpacecraftConfig()

# =====================================
# 2. INITIAL SPACECRAFT STATE
# =====================================

state = SpacecraftState(
    x=0.0,
    y=2.85,
    vx=0.0,
    vy=-3.0,
    theta=0.0,
    omega=0.0,
    fuel=200.0
)

# =====================================
# 3. LANDING GEAR GEOMETRY
# =====================================

geometry = calculate_landing_gear(
    state,
    config
)

# =====================================
# 4. RESOLVE COLLISION
# =====================================

result = resolve_multiple_contact_collision(
    state=state,
    geometry=geometry,
    config=config,
    restitution=0.1,
    friction_coefficient=0.6
)

# =====================================
# 5. DISPLAY RESULTS
# =====================================

print("\n====================================")
print("SIMULTANEOUS TWO-FOOT COLLISION")
print("====================================")

print("Collision:", result["collision_occurred"])
print("Contact count:", result["contact_count"])

print("Mass:", result["mass"])
print("Moment of inertia:", result["moment_of_inertia"])

print("Iterations:", result["iterations"])
print("Converged:", result["converged"])

print("\nINITIAL STATE VELOCITY")
print(result["initial_state_velocity"])

print("\nFINAL STATE VELOCITY")
print(result["final_state_velocity"])

print("\nVELOCITY CHANGE")
print(result["delta_velocity"])

# =====================================
# 6. CONTACT DETAILS
# =====================================

for contact in result["contacts"]:

    print("\nFoot:", contact["foot"])

    print("Initial velocity:", contact["initial_velocity"])

    print("Final velocity:", contact["final_velocity"])

    print("Normal impulse:", contact["normal_impulse"])

    print("Tangential impulse:", contact["tangential_impulse"])

    print("Maximum friction:", contact["maximum_friction"])

# =====================================
# 7. VALIDATION
# =====================================

assert result["collision_occurred"]

assert result["contact_count"] == 2

assert result["converged"]

assert result["iterations"] <= 100

# Symmetric vertical descent must not create rotation.
assert abs(state.omega) < 1e-7

# Both contacts should receive positive normal impulses.
for contact in result["contacts"]:

    assert contact["normal_impulse"] > 0

    assert abs(contact["tangential_impulse"]) <= (
        contact["maximum_friction"] + 1e-8
    )

    assert abs(
        contact["final_velocity"][1]
        - contact["normal_target_velocity"]
    ) < 1e-6

# Final vertical velocity should match restitution.
assert abs(state.vy - 0.3) < 1e-6

print("\nALL TWO-FOOT COLLISION TESTS PASSED")