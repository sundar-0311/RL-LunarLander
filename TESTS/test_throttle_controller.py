
import math

from spacecraft.configuration import SpacecraftConfig
from control.throttle_controller import ThrottleController


config = SpacecraftConfig()

controller = ThrottleController()

print("=" * 55)
print("THROTTLE CONTROLLER VALIDATION")
print("=" * 55)


# ==========================================
# TEST 1: NORMAL THROTTLE CALCULATION
# ==========================================

print("\nTEST 1: NORMAL THROTTLE")

result = controller.update(
    desired_vertical_acceleration=0.38,
    estimated_mass=1000.0,
    config=config
)

print("Throttle:", result["throttle"])
print("Required thrust:", result["required_thrust"])

assert math.isclose(
    result["throttle"],
    1.0,
    abs_tol=1e-9
)

assert math.isclose(
    result["achievable_vertical_acceleration"],
    0.38,
    abs_tol=1e-9
)

print("RESULT: PASS")


# ==========================================
# TEST 2: PARTIAL THROTTLE
# ==========================================

print("\nTEST 2: PARTIAL THROTTLE")

result = controller.update(
    desired_vertical_acceleration=-0.62,
    estimated_mass=1000.0,
    config=config
)

print("Throttle:", result["throttle"])
print("Required thrust:", result["required_thrust"])

assert math.isclose(
    result["throttle"],
    0.5,
    abs_tol=1e-9
)

assert not result["saturated"]

print("RESULT: PASS")


# ==========================================
# TEST 3: MAXIMUM THROTTLE SATURATION
# ==========================================

print("\nTEST 3: MAXIMUM THROTTLE")

result = controller.update(
    desired_vertical_acceleration=5.0,
    estimated_mass=1000.0,
    config=config
)

print("Throttle:", result["throttle"])
print(
    "Achievable acceleration:",
    result["achievable_vertical_acceleration"]
)

assert result["throttle"] == 1.0

assert result["saturated"]

print("RESULT: PASS")


# ==========================================
# TEST 4: GIMBAL ANGLE EFFECT
# ==========================================

print("\nTEST 4: GIMBAL EFFECT")

result = controller.update(
    desired_vertical_acceleration=0.38,
    estimated_mass=1000.0,
    config=config,
    thrust_angle=math.radians(5.0)
)

print("Throttle:", result["throttle"])
print("Thrust angle:", math.degrees(result["thrust_angle"]))

assert result["throttle"] > 1.0 or result["saturated"]

print("RESULT: PASS")


# ==========================================
# TEST 5: ZERO DESIRED NET ACCELERATION
# ==========================================

print("\nTEST 5: HOVER THROTTLE")

result = controller.update(
    desired_vertical_acceleration=0.0,
    estimated_mass=1000.0,
    config=config
)

expected_throttle = (
    1000.0 * config.lunar_gravity
    / config.max_thrust
)

print("Throttle:", result["throttle"])
print("Expected:", expected_throttle)

assert math.isclose(
    result["throttle"],
    expected_throttle,
    abs_tol=1e-9
)

print("RESULT: PASS")


# ==========================================
# TEST 6: INVALID MASS
# ==========================================

print("\nTEST 6: INVALID MASS")

try:

    controller.update(
        desired_vertical_acceleration=1.0,
        estimated_mass=0.0,
        config=config
    )

    raise AssertionError(
        "Invalid mass was accepted."
    )

except ValueError:

    print("Invalid mass correctly rejected.")

print("RESULT: PASS")


# ==========================================
# TEST 7: RESET
# ==========================================

print("\nTEST 7: RESET")

controller.update(
    desired_vertical_acceleration=0.0,
    estimated_mass=1000.0,
    config=config
)

controller.reset()

assert controller.last_throttle == 0.0

assert controller.last_required_thrust == 0.0

print("Controller reset successfully.")

print("RESULT: PASS")


print("\n" + "=" * 55)
print("THROTTLE CONTROLLER TESTS COMPLETED")
print("=" * 55)
