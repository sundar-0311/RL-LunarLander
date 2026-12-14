from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig

from physics.torque import calculate_engine_torque

import math


config = SpacecraftConfig()

print("=" * 50)
print("ENGINE TORQUE TEST")
print("=" * 50)


# ==========================================
# TEST 1: VERTICAL THRUST
# ==========================================

print("\nTEST 1: VERTICAL THRUST")

state = SpacecraftState(
    fuel=200,
    theta=0
)

result = calculate_engine_torque(
    state,
    config,
    thrust=2000,
    gimbal_angle=0
)

print("Expected torque: 0 Nm")
print("Actual torque:", result["torque"])

assert math.isclose(result["torque"], 0, abs_tol=1e-9)

print("TEST 1 PASSED")


# ==========================================
# TEST 2: POSITIVE GIMBAL
# ==========================================

print("\nTEST 2: POSITIVE GIMBAL")

state = SpacecraftState(
    fuel=200,
    theta=0
)

result = calculate_engine_torque(
    state,
    config,
    thrust=2000,
    gimbal_angle=math.radians(5)
)

expected_torque = -2 * 2000 * math.sin(math.radians(5))

print("Expected torque:", expected_torque)
print("Actual torque:", result["torque"])

assert math.isclose(
    result["torque"],
    expected_torque,
    rel_tol=1e-9
)

print("TEST 2 PASSED")


# ==========================================
# TEST 3: NEGATIVE GIMBAL
# ==========================================

print("\nTEST 3: NEGATIVE GIMBAL")

state = SpacecraftState(
    fuel=200,
    theta=0
)

result = calculate_engine_torque(
    state,
    config,
    thrust=2000,
    gimbal_angle=math.radians(-5)
)

print("Expected positive torque")
print("Actual torque:", result["torque"])

assert result["torque"] > 0

print("TEST 3 PASSED")


# ==========================================
# TEST 4: ROTATED SPACECRAFT WITH GIMBAL
# ==========================================

print("\nTEST 4: ROTATED SPACECRAFT WITH GIMBAL")

state = SpacecraftState(
    fuel=200,
    theta=math.radians(30)
)

result = calculate_engine_torque(
    state,
    config,
    thrust=2000,
    gimbal_angle=math.radians(5)
)

print("Spacecraft orientation: 30 degrees")
print("Engine gimbal angle: 5 degrees")

print("Engine world X:", result["engine_x"])
print("Engine world Y:", result["engine_y"])

print("Thrust X:", result["thrust_x"])
print("Thrust Y:", result["thrust_y"])

print("Calculated torque:", result["torque"])

expected_torque = -2 * 2000 * math.sin(math.radians(5))

print("Expected torque:", expected_torque)

assert math.isclose(
    result["torque"],
    expected_torque,
    rel_tol=1e-9
)

print("TEST 4 PASSED")

# ==========================================
# TEST 5: INVALID THRUST
# ==========================================

print("\nTEST 5: INVALID THRUST")

state = SpacecraftState(fuel=200)

try:
    calculate_engine_torque(
        state,
        config,
        thrust=-100,
        gimbal_angle=0
    )

    print("FAILED: Negative thrust accepted")

except ValueError:
    print("PASSED: Negative thrust rejected")


print("\n" + "=" * 50)
print("ENGINE TORQUE TESTS COMPLETED")
print("=" * 50)