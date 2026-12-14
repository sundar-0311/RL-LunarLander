import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.landing_gear import (
    calculate_landing_gear,
    detect_ground_contact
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
        fuel=config.initial_fuel,
        time=0.0
    )


def check_contact(y, theta=0.0):
    state = create_state(y, theta)

    geometry = calculate_landing_gear(
        state,
        config
    )

    return detect_ground_contact(
        geometry,
        config
    )


print("=" * 55)
print("GROUND CONTACT DETECTION TEST")
print("=" * 55)


# TEST 1: Spacecraft safely above ground

result = check_contact(100.0)

assert result["any_contact"] is False
assert result["left_contact"] is False
assert result["right_contact"] is False

print("TEST 1 PASSED: No contact above ground")


# TEST 2: Both feet exactly touching ground

result = check_contact(2.85)

assert result["left_contact"] is True
assert result["right_contact"] is True
assert result["both_feet_contact"] is True

print("TEST 2 PASSED: Both feet touching ground")


# TEST 3: Both feet below ground

result = check_contact(2.0)

assert result["left_contact"] is True
assert result["right_contact"] is True

assert result["left_penetration"] > 0
assert result["right_penetration"] > 0

print("TEST 3 PASSED: Ground penetration detected")


# TEST 4: Rotated spacecraft above ground

result = check_contact(
    y=100.0,
    theta=0.3
)

assert result["any_contact"] is False

print("TEST 4 PASSED: Rotated spacecraft above ground")


# TEST 5: Contact at a rotated orientation

result = check_contact(
    y=2.85,
    theta=0.3
)

assert result["any_contact"] is True

print("TEST 5 PASSED: Rotated landing gear contact detected")


print("=" * 55)
print("ALL GROUND CONTACT TESTS PASSED")
print("=" * 55)