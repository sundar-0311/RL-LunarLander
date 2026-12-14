import math

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from physics.integrator import simulation_step


config = SpacecraftConfig()

print("=" * 60)
print("FULL SPACECRAFT INTEGRATION TEST")
print("=" * 60)


# ==========================================
# TEST 1: ENGINE GIMBAL ROTATION
# ==========================================

print("\nTEST 1: ENGINE GIMBAL ROTATION")

state = SpacecraftState(fuel=200)

result = simulation_step(
    state,
    config,
    throttle=1.0,
    gimbal_angle=math.radians(5)
)

print("Engine torque:", result["engine_torque"])
print("Angular velocity:", state.omega)
print("Orientation:", math.degrees(state.theta))

assert result["engine_torque"] < 0
assert state.omega < 0
assert state.theta < 0

print("TEST 1 PASSED")


# ==========================================
# TEST 2: RCS ROTATION
# ==========================================

print("\nTEST 2: RCS ROTATION")

state = SpacecraftState(fuel=200)

result = simulation_step(
    state,
    config,
    throttle=0.0,
    gimbal_angle=0.0,
    active_thrusters={
        "upper": True,
        "lower": True
    }
)

print("RCS torque:", result["rcs_torque"])
print("Angular velocity:", state.omega)
print("Orientation:", math.degrees(state.theta))

assert math.isclose(
    result["rcs_torque"],
    40.0,
    abs_tol=1e-6
)

assert state.omega > 0
assert state.theta > 0

print("TEST 2 PASSED")


# ==========================================
# TEST 3: ENGINE + RCS SIMULTANEOUSLY
# ==========================================

print("\nTEST 3: ENGINE + RCS SIMULTANEOUSLY")

state = SpacecraftState(fuel=200)

result = simulation_step(
    state,
    config,
    throttle=1.0,
    gimbal_angle=math.radians(5),
    active_thrusters={
        "upper": True,
        "lower": True
    }
)

print("Engine torque:", result["engine_torque"])
print("RCS torque:", result["rcs_torque"])
print("Average torque:", result["average_torque"])
print("Angular velocity:", state.omega)

expected_torque = (
    result["engine_torque"] + result["rcs_torque"]
)

assert math.isclose(
    result["average_torque"],
    expected_torque,
    abs_tol=1e-6
)

assert state.omega < 0

print("TEST 3 PASSED")


# ==========================================
# TEST 4: ROTATED SPACECRAFT THRUST DIRECTION
# ==========================================

print("\nTEST 4: ROTATED SPACECRAFT THRUST DIRECTION")

state = SpacecraftState(
    fuel=200,
    theta=math.pi / 2
)

result = simulation_step(
    state,
    config,
    throttle=1.0,
    gimbal_angle=0.0
)

horizontal_thrust = result["burn_diagnostics"]["thrust_x"]
vertical_thrust = result["burn_diagnostics"]["thrust_y"]

print("Horizontal thrust:", horizontal_thrust)
print("Vertical thrust:", vertical_thrust)

assert math.isclose(
    horizontal_thrust,
    2000,
    abs_tol=1e-6
)

assert math.isclose(
    vertical_thrust,
    0,
    abs_tol=1e-6
)

print("TEST 4 PASSED")


# ==========================================
# FINAL RESULT
# ==========================================

print("\n" + "=" * 60)
print("ALL FULL INTEGRATION TESTS COMPLETED")
print("=" * 60)