import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.landing_gear import (
    calculate_landing_gear,
    identify_contact_points
)


config = SpacecraftConfig()


def create_state(y, theta=0.0):

    return SpacecraftState(
        x=0.0,
        y=y,
        vx=0.0,
        vy=0.0,
        theta=theta,
        omega=0.0,
        fuel=200.0,
        time=0.0
    )


print("=" * 65)
print("MULTIPLE CONTACT POINT DETECTION TEST")
print("=" * 65)


# ==========================================================
# TEST 1: NO CONTACT
# ==========================================================

print("\nTEST 1: NO CONTACT")

state1 = create_state(y=10.0)

geometry1 = calculate_landing_gear(state1, config)

result1 = identify_contact_points(geometry1, config)

assert result1["contact_count"] == 0
assert not result1["any_contact"]
assert not result1["both_feet_contact"]

print("Contact count:", result1["contact_count"])
print("TEST 1 PASSED")


# ==========================================================
# TEST 2: BOTH FEET CONTACT
# ==========================================================

print("\nTEST 2: BOTH FEET CONTACT")

state2 = create_state(y=2.85)

geometry2 = calculate_landing_gear(state2, config)

result2 = identify_contact_points(geometry2, config)

assert result2["contact_count"] == 2
assert result2["left_contact"] is not None
assert result2["right_contact"] is not None
assert result2["both_feet_contact"]

print("Contact count:", result2["contact_count"])

for contact in result2["contact_points"]:
    print(
        contact["foot"],
        "contact:",
        contact["contact_point"]
    )

print("TEST 2 PASSED")


# ==========================================================
# TEST 3: ONLY ONE FOOT CONTACT
# ==========================================================

print("\nTEST 3: SINGLE FOOT CONTACT")

# Positive theta raises the left foot and lowers the right.
state3 = create_state(y=2.85, theta=0.1)

geometry3 = calculate_landing_gear(state3, config)

result3 = identify_contact_points(geometry3, config)

assert result3["contact_count"] == 1
assert result3["right_contact"] is not None
assert result3["left_contact"] is None
assert not result3["both_feet_contact"]

print("Contact count:", result3["contact_count"])
print("Contacting foot:", result3["contact_points"][0]["foot"])
print("Contact point:", result3["contact_points"][0]["contact_point"])

print("TEST 3 PASSED")


# ==========================================================
# TEST 4: PENETRATION MEASUREMENT
# ==========================================================

print("\nTEST 4: PENETRATION MEASUREMENT")

state4 = create_state(y=2.0)

geometry4 = calculate_landing_gear(state4, config)

result4 = identify_contact_points(geometry4, config)

assert result4["contact_count"] == 2

for contact in result4["contact_points"]:
    assert contact["penetration"] > 0

    print(
        contact["foot"],
        "penetration:",
        f"{contact['penetration']:.4f} m"
    )

print("TEST 4 PASSED")


# ==========================================================
# SUMMARY
# ==========================================================

print("\n" + "=" * 65)
print("ALL MULTIPLE CONTACT TESTS PASSED")
print("=" * 65)