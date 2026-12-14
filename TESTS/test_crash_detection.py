import sys
from pathlib import Path

import math

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.landing_gear import (
    calculate_landing_gear,
    evaluate_crash
)


# ============================================================
# CONFIGURATION
# ============================================================

config = SpacecraftConfig()

GROUND_Y = 2.85

print("\n========================================")
print("CRASH DETECTION VALIDATION")
print("========================================")


# ============================================================
# HELPER FUNCTION
# ============================================================

def create_test_state(
    y=GROUND_Y,
    vx=0.0,
    vy=0.0,
    theta=0.0,
    omega=0.0
):

    return SpacecraftState(
        x=0.0,
        y=y,
        vx=vx,
        vy=vy,
        theta=theta,
        omega=omega,
        fuel=config.initial_fuel,
        time=0.0
    )


def run_test(
    test_name,
    state,
    expected_status
):

    geometry = calculate_landing_gear(
        state,
        config
    )

    result = evaluate_crash(
        state,
        geometry,
        config
    )

    passed = result["status"] == expected_status

    print(f"\n{test_name}")
    print("-" * 45)

    print(f"Expected: {expected_status}")
    print(f"Actual:   {result['status']}")

    print(f"Crashed:  {result['crashed']}")

    print(f"Reasons:  {result['reasons']}")

    print(f"Result:   {'PASS' if passed else 'FAIL'}")

    assert passed, (
        f"{test_name} failed: "
        f"expected {expected_status}, "
        f"received {result['status']}"
    )


# ============================================================
# TEST 1 — SAFE LANDING
# ============================================================

state = create_test_state(
    vx=0.0,
    vy=0.0,
    theta=0.0,
    omega=0.0
)

run_test(
    "TEST 1: SAFE LANDING",
    state,
    "SAFE_LANDING"
)


# ============================================================
# TEST 2 — EXCESSIVE VERTICAL SPEED
# ============================================================

state = create_test_state(
    vx=0.0,
    vy=-5.0,
    theta=0.0,
    omega=0.0
)

run_test(
    "TEST 2: EXCESSIVE VERTICAL SPEED",
    state,
    "CRASHED"
)


# ============================================================
# TEST 3 — EXCESSIVE HORIZONTAL SPEED
# ============================================================

state = create_test_state(
    vx=3.0,
    vy=0.0,
    theta=0.0,
    omega=0.0
)

run_test(
    "TEST 3: EXCESSIVE HORIZONTAL SPEED",
    state,
    "CRASHED"
)


# ============================================================
# TEST 4 — EXCESSIVE ANGULAR VELOCITY
# ============================================================

state = create_test_state(
    vx=0.0,
    vy=0.0,
    theta=0.0,
    omega=0.5
)

run_test(
    "TEST 4: EXCESSIVE ANGULAR VELOCITY",
    state,
    "CRASHED"
)


# ============================================================
# TEST 5 — EXCESSIVE TILT
# ============================================================

state = create_test_state(
    vx=0.0,
    vy=0.0,
    theta=math.radians(15.0),
    omega=0.0
)

run_test(
    "TEST 5: EXCESSIVE TILT",
    state,
    "CRASHED"
)


# ============================================================
# TEST 6 — AIRBORNE SPACECRAFT
# ============================================================

state = create_test_state(
    y=10.0,
    vx=0.0,
    vy=-5.0,
    theta=0.0,
    omega=0.0
)

run_test(
    "TEST 6: AIRBORNE SPACECRAFT",
    state,
    "AIRBORNE"
)


# ============================================================
# FINAL SUMMARY
# ============================================================

print("\n========================================")
print("CRASH DETECTION TESTS COMPLETED")
print("========================================")
print("All six test cases passed.")
print("========================================\n")