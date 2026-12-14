import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.landing_gear import (
    calculate_landing_gear,
    prepare_multiple_contact_collision
)


config = SpacecraftConfig()

state = SpacecraftState(
    x=0.0,
    y=2.85,
    vx=0.0,
    vy=-3.0,
    theta=0.0,
    omega=0.0,
    fuel=200.0
)

geometry = calculate_landing_gear(
    state,
    config
)

result = prepare_multiple_contact_collision(
    state,
    geometry,
    config
)

print("\n================================")
print("MULTIPLE CONTACT PREPARATION")
print("================================")

print("Mass:", result["mass"])
print("Moment of inertia:", result["moment_of_inertia"])
print("Contact count:", result["contact_count"])
print("Collision occurred:", result["collision_occurred"])

for contact in result["contacts"]:

    print("\nFoot:", contact["foot"])

    print(
        "Contact point:",
        contact["contact_point"]
    )

    print(
        "Initial velocity:",
        contact["initial_velocity"]
    )

    print(
        "Normal target velocity:",
        contact["normal_target_velocity"]
    )

    print(
        "Effective mass matrix:\n",
        contact["effective_mass_matrix"]
    )

    assert np.all(
        np.isfinite(contact["effective_mass_matrix"])
    )

    assert np.all(
        np.linalg.eigvalsh(
            contact["effective_mass_matrix"]
        ) > 0
    )

assert result["contact_count"] == 2
assert result["collision_occurred"]

print("\nALL PREPARATION TESTS PASSED")
