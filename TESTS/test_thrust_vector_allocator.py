import math

from spacecraft.configuration import SpacecraftConfig
from estimation.estimated_state import EstimatedState

from control.thrust_vector_allocator import (
    ThrustVectorAllocator
)


def create_estimated_state(theta=0.0):

    return EstimatedState(
        x=0.0,
        y=100.0,
        vx=0.0,
        vy=0.0,
        theta=theta,
        omega=0.0,
        time=0.0
    )


def run_tests():

    config = SpacecraftConfig()

    allocator = ThrustVectorAllocator(config)

    state = create_estimated_state()

    mass = 1000.0

    print("=" * 60)
    print("THRUST VECTOR ALLOCATOR VALIDATION")
    print("=" * 60)

    # =====================================
    # TEST 1: VERTICAL HOVER
    # =====================================

    print("\nTEST 1: VERTICAL HOVER")

    result = allocator.update(
        desired_horizontal_acceleration=0.0,
        desired_vertical_acceleration=0.0,
        estimated_state=state,
        estimated_mass=mass
    )

    expected_throttle = (
        mass * config.lunar_gravity
        / config.max_thrust
    )

    assert math.isclose(
        result["throttle"],
        expected_throttle,
        abs_tol=1e-9
    )

    assert math.isclose(result["gimbal_angle"], 0.0)

    print("Throttle:", result["throttle"])
    print("Gimbal:", math.degrees(result["gimbal_angle"]))
    print("RESULT: PASS")

    # =====================================
    # TEST 2: HORIZONTAL ACCELERATION
    # =====================================

    print("\nTEST 2: HORIZONTAL ACCELERATION")

    result = allocator.update(
        desired_horizontal_acceleration=0.1,
        desired_vertical_acceleration=0.0,
        estimated_state=state,
        estimated_mass=mass
    )

    assert result["gimbal_angle"] > 0

    assert not result["gimbal_saturated"]

    print("Gimbal:", math.degrees(result["gimbal_angle"]))
    print("Achievable Ax:",
          result["achievable_horizontal_acceleration"])
    print("RESULT: PASS")

    # =====================================
    # TEST 3: GIMBAL SATURATION
    # =====================================

    print("\nTEST 3: GIMBAL SATURATION")

    result = allocator.update(
        desired_horizontal_acceleration=0.5,
        desired_vertical_acceleration=0.0,
        estimated_state=state,
        estimated_mass=mass
    )

    assert result["gimbal_saturated"]

    assert math.isclose(
        abs(result["gimbal_angle"]),
        config.max_gimbal_angle,
        abs_tol=1e-9
    )

    print("Commanded gimbal:",
          math.degrees(result["gimbal_angle"]))
    print("Saturated:", result["gimbal_saturated"])
    print("RESULT: PASS")

    # =====================================
    # TEST 4: NEGATIVE HORIZONTAL ACCELERATION
    # =====================================

    print("\nTEST 4: NEGATIVE HORIZONTAL ACCELERATION")

    result = allocator.update(
        desired_horizontal_acceleration=-0.1,
        desired_vertical_acceleration=0.0,
        estimated_state=state,
        estimated_mass=mass
    )

    assert result["gimbal_angle"] < 0

    print("Gimbal:", math.degrees(result["gimbal_angle"]))
    print("RESULT: PASS")

    # =====================================
    # TEST 5: THRUST SATURATION
    # =====================================

    print("\nTEST 5: THRUST SATURATION")

    result = allocator.update(
        desired_horizontal_acceleration=0.0,
        desired_vertical_acceleration=5.0,
        estimated_state=state,
        estimated_mass=mass
    )

    assert result["throttle"] == 1.0
    assert result["thrust_saturated"]

    print("Throttle:", result["throttle"])
    print("Required thrust:", result["required_thrust"])
    print("Actual thrust:", result["actual_thrust"])
    print("RESULT: PASS")

    # =====================================
    # TEST 6: TILTED SPACECRAFT
    # =====================================

    print("\nTEST 6: TILTED SPACECRAFT")

    tilted_state = create_estimated_state(
        theta=math.radians(3.0)
    )

    result = allocator.update(
        desired_horizontal_acceleration=0.1,
        desired_vertical_acceleration=0.0,
        estimated_state=tilted_state,
        estimated_mass=mass
    )

    expected_angle = (
        math.atan2(
            mass * 0.1,
            mass * config.lunar_gravity
        )
        - math.radians(3.0)
    )

    assert math.isclose(
        result["gimbal_angle"],
        expected_angle,
        abs_tol=1e-9
    )

    print("Gimbal:", math.degrees(result["gimbal_angle"]))
    print("RESULT: PASS")

    # =====================================
    # TEST 7: INVALID MASS
    # =====================================

    print("\nTEST 7: INVALID MASS")

    try:

        allocator.update(
            desired_horizontal_acceleration=0.1,
            desired_vertical_acceleration=0.0,
            estimated_state=state,
            estimated_mass=0.0
        )

        assert False, "Expected ValueError"

    except ValueError:

        print("Invalid mass correctly rejected.")
        print("RESULT: PASS")

    # =====================================
    # TEST 8: RESET
    # =====================================

    print("\nTEST 8: RESET")

    allocator.update(
        desired_horizontal_acceleration=0.1,
        desired_vertical_acceleration=0.0,
        estimated_state=state,
        estimated_mass=mass
    )

    allocator.reset()

    assert allocator.last_result is None

    print("Allocator reset successfully.")
    print("RESULT: PASS")

    print("\n" + "=" * 60)
    print("THRUST VECTOR ALLOCATOR TESTS COMPLETED")
    print("=" * 60)

    # ============================================================
# ADDITIONAL REGRESSION TESTS — NEGATIVE THRUST PREVENTION
# ============================================================

import math

from spacecraft.configuration import SpacecraftConfig
from estimation.estimated_state import EstimatedState
from control.thrust_vector_allocator import ThrustVectorAllocator


config = SpacecraftConfig()
allocator = ThrustVectorAllocator(config)

state = EstimatedState(
    x=0.0,
    y=100.0,
    vx=0.0,
    vy=0.0,
    theta=0.0,
    omega=0.0,
    time=0.0
)

MASS = 1000.0
GRAVITY = config.lunar_gravity


# ============================================================
# TEST 9: STRONG DOWNWARD ACCELERATION
# ============================================================

print("\nTEST 9: NEGATIVE VERTICAL ACCELERATION")

result = allocator.update(
    desired_horizontal_acceleration=0.0,
    desired_vertical_acceleration=-5.0,
    estimated_state=state,
    estimated_mass=MASS
)

print("Throttle:", result["throttle"])
print("Actual thrust:", result["actual_thrust"])
print(
    "Achievable vertical acceleration:",
    result["achievable_vertical_acceleration"]
)

assert result["throttle"] == 0.0
assert result["actual_thrust"] == 0.0

assert math.isclose(
    result["achievable_vertical_acceleration"],
    -GRAVITY,
    abs_tol=1e-9
)

assert result["actual_thrust"] >= 0.0
assert result["throttle"] >= 0.0

print("RESULT: PASS")


# ============================================================
# TEST 10: DOWNWARD + HORIZONTAL ACCELERATION
# ============================================================

print("\nTEST 10: DOWNWARD AND HORIZONTAL ACCELERATION")

result = allocator.update(
    desired_horizontal_acceleration=1.0,
    desired_vertical_acceleration=-5.0,
    estimated_state=state,
    estimated_mass=MASS
)

print("Throttle:", result["throttle"])
print("Actual thrust:", result["actual_thrust"])
print("Gimbal:", math.degrees(result["gimbal_angle"]))

assert result["throttle"] == 0.0
assert result["actual_thrust"] == 0.0

assert result["actual_thrust"] >= 0.0
assert result["throttle"] >= 0.0

print("RESULT: PASS")


# ============================================================
# TEST 11: NORMAL HOVER REGRESSION
# ============================================================

print("\nTEST 11: NORMAL HOVER REGRESSION")

result = allocator.update(
    desired_horizontal_acceleration=0.0,
    desired_vertical_acceleration=0.0,
    estimated_state=state,
    estimated_mass=MASS
)

expected_throttle = (
    MASS * GRAVITY / config.max_thrust
)

print("Expected throttle:", expected_throttle)
print("Actual throttle:", result["throttle"])
print("Actual thrust:", result["actual_thrust"])

assert math.isclose(
    result["throttle"],
    expected_throttle,
    abs_tol=1e-9
)

assert math.isclose(
    result["actual_thrust"],
    MASS * GRAVITY,
    abs_tol=1e-9
)

assert result["actual_thrust"] >= 0.0
assert result["throttle"] >= 0.0

print("RESULT: PASS")


print("\n==============================================")
print("ALL ADDITIONAL REGRESSION TESTS PASSED")
print("==============================================")


if __name__ == "__main__":
    run_tests()