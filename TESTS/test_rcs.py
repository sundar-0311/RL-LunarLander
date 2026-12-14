from spacecraft.state import SpacecraftState

from physics.rcs import calculate_rcs_effects

import math


print("=" * 55)
print("REACTION CONTROL SYSTEM TEST")
print("=" * 55)


# ==========================================
# TEST 1: BOTH THRUSTERS ACTIVE
# ==========================================

print("\nTEST 1: BOTH THRUSTERS ACTIVE")

state = SpacecraftState(
    fuel=200,
    theta=0
)

result = calculate_rcs_effects(
    state,
    {
        "upper": True,
        "lower": True
    }
)

print("Net horizontal force:", result["force_x"])
print("Net vertical force:", result["force_y"])
print("Total torque:", result["total_torque"])

assert math.isclose(result["force_x"], 0, abs_tol=1e-9)
assert math.isclose(result["force_y"], 0, abs_tol=1e-9)

assert math.isclose(result["total_torque"], 40)

print("TEST 1 PASSED")


# ==========================================
# TEST 2: UPPER THRUSTER ONLY
# ==========================================

print("\nTEST 2: UPPER THRUSTER ONLY")

state = SpacecraftState(fuel=200)

result = calculate_rcs_effects(
    state,
    {
        "upper": True,
        "lower": False
    }
)

print("Horizontal force:", result["force_x"])
print("Vertical force:", result["force_y"])
print("Torque:", result["total_torque"])

assert math.isclose(result["force_x"], 10)
assert math.isclose(result["total_torque"], 20)

print("TEST 2 PASSED")


# ==========================================
# TEST 3: LOWER THRUSTER ONLY
# ==========================================

print("\nTEST 3: LOWER THRUSTER ONLY")

state = SpacecraftState(fuel=200)

result = calculate_rcs_effects(
    state,
    {
        "upper": False,
        "lower": True
    }
)

print("Horizontal force:", result["force_x"])
print("Vertical force:", result["force_y"])
print("Torque:", result["total_torque"])

assert math.isclose(result["force_x"], -10)
assert math.isclose(result["total_torque"], 20)

print("TEST 3 PASSED")


# ==========================================
# TEST 4: NO THRUSTERS ACTIVE
# ==========================================

print("\nTEST 4: NO THRUSTERS ACTIVE")

state = SpacecraftState(fuel=200)

result = calculate_rcs_effects(
    state,
    {
        "upper": False,
        "lower": False
    }
)

print("Horizontal force:", result["force_x"])
print("Vertical force:", result["force_y"])
print("Torque:", result["total_torque"])

assert result["force_x"] == 0
assert result["force_y"] == 0
assert result["total_torque"] == 0

print("TEST 4 PASSED")


# ==========================================
# TEST 5: ROTATED SPACECRAFT
# ==========================================

print("\nTEST 5: ROTATED SPACECRAFT")

state = SpacecraftState(
    fuel=200,
    theta=math.radians(30)
)

result = calculate_rcs_effects(
    state,
    {
        "upper": True,
        "lower": True
    }
)

print("Net horizontal force:", result["force_x"])
print("Net vertical force:", result["force_y"])
print("Total torque:", result["total_torque"])

assert math.isclose(result["force_x"], 0, abs_tol=1e-9)
assert math.isclose(result["force_y"], 0, abs_tol=1e-9)

assert math.isclose(result["total_torque"], 40)

print("TEST 5 PASSED")


# ==========================================
# TEST 6: INVALID THRUSTER COMMAND
# ==========================================

print("\nTEST 6: INVALID THRUSTER COMMAND")

state = SpacecraftState(fuel=200)

try:

    calculate_rcs_effects(
        state,
        {
            "upper": "active",
            "lower": False
        }
    )

    print("FAILED: Invalid command accepted")

except ValueError:

    print("PASSED: Invalid command rejected")


# ==========================================
# FINAL RESULT
# ==========================================

print("\n" + "=" * 55)
print("RCS TESTS COMPLETED")
print("=" * 55)