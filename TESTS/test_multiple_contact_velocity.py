import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.landing_gear import (
    calculate_landing_gear,
    identify_contact_points,
    analyze_multiple_contact_velocities
)


config = SpacecraftConfig()


def create_state(y, vx, vy, omega=0.0, theta=0.0):

    return SpacecraftState(
        x=0.0,
        y=y,
        vx=vx,
        vy=vy,
        theta=theta,
        omega=omega,
        fuel=200.0,
        time=0.0
    )


print("=" * 65)
print("MULTIPLE CONTACT VELOCITY ANALYSIS")
print("=" * 65)


# ==========================================================
# TEST 1: BOTH FEET MOVING DOWNWARD
# ==========================================================

print("\nTEST 1: PURE VERTICAL DESCENT")

state1 = create_state(
    y=2.85,
    vx=0.0,
    vy=-3.0
)

geometry1 = calculate_landing_gear(state1, config)
contacts1 = identify_contact_points(geometry1, config)

result1 = analyze_multiple_contact_velocities(
    contacts1, state1
)

assert result1["contact_count"] == 2

for contact in result1["contacts"]:

    assert np.isclose(contact["normal_velocity"], -3.0)
    assert np.isclose(contact["tangential_velocity"], 0.0)
    assert contact["is_approaching"]

    print(
        contact["foot"],
        "velocity:",
        contact["velocity"]
    )

print("TEST 1 PASSED")


# ==========================================================
# TEST 2: ROTATIONAL MOVEMENT
# ==========================================================

print("\nTEST 2: ROTATIONAL VELOCITY")

state2 = create_state(
    y=2.85,
    vx=0.0,
    vy=0.0,
    omega=0.5
)

geometry2 = calculate_landing_gear(state2, config)
contacts2 = identify_contact_points(geometry2, config)

result2 = analyze_multiple_contact_velocities(
    contacts2, state2
)

left = next(
    item for item in result2["contacts"]
    if item["foot"] == "left"
)

right = next(
    item for item in result2["contacts"]
    if item["foot"] == "right"
)

assert left["normal_velocity"] > 0
assert right["normal_velocity"] < 0

print("Left foot velocity:", left["velocity"])
print("Right foot velocity:", right["velocity"])

print("TEST 2 PASSED")


# ==========================================================
# TEST 3: COMBINED TRANSLATION AND ROTATION
# ==========================================================

print("\nTEST 3: COMBINED MOTION")

state3 = create_state(
    y=2.85,
    vx=2.0,
    vy=-2.0,
    omega=0.5
)

geometry3 = calculate_landing_gear(state3, config)
contacts3 = identify_contact_points(geometry3, config)

result3 = analyze_multiple_contact_velocities(
    contacts3, state3
)

assert result3["contact_count"] == 2

for contact in result3["contacts"]:

    assert np.all(np.isfinite(contact["velocity"]))

    print(
        contact["foot"],
        "normal velocity:",
        contact["normal_velocity"],
        "tangential velocity:",
        contact["tangential_velocity"]
    )

print("TEST 3 PASSED")


# ==========================================================
# TEST 4: NO CONTACTS
# ==========================================================

print("\nTEST 4: NO CONTACTS")

state4 = create_state(
    y=10.0,
    vx=0.0,
    vy=0.0
)

geometry4 = calculate_landing_gear(state4, config)
contacts4 = identify_contact_points(geometry4, config)

result4 = analyze_multiple_contact_velocities(
    contacts4, state4
)

assert result4["contact_count"] == 0
assert len(result4["contacts"]) == 0
assert not result4["any_approaching"]
assert not result4["any_separating"]

print("Contact count:", result4["contact_count"])
print("TEST 4 PASSED")


# ==========================================================
# SUMMARY
# ==========================================================

print("\n" + "=" * 65)
print("ALL MULTIPLE CONTACT VELOCITY TESTS PASSED")
print("=" * 65)