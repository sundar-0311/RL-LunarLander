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

# TEST 1: Impossible downward thrust
result = allocator.update(
    desired_horizontal_acceleration=0.0,
    desired_vertical_acceleration=-5.0,
    estimated_state=state,
    estimated_mass=1000.0
)

print("\nTEST 1: DOWNWARD THRUST REQUEST")
print("Throttle:", result["throttle"])
print("Actual thrust:", result["actual_thrust"])
print("Achievable vertical acceleration:",
      result["achievable_vertical_acceleration"])
print("Request unachievable:", result["achievable_vertical_acceleration"] > result["desired_vertical_acceleration"])

assert result["throttle"] == 0.0
assert result["actual_thrust"] == 0.0
assert math.isclose(
    result["achievable_vertical_acceleration"],
    -config.lunar_gravity,
    abs_tol=1e-9
)
assert result["achievable_vertical_acceleration"] > result["desired_vertical_acceleration"]

print("RESULT: PASS")


# TEST 2: Hover
allocator.reset()

result = allocator.update(
    desired_horizontal_acceleration=0.0,
    desired_vertical_acceleration=0.0,
    estimated_state=state,
    estimated_mass=1000.0
)

print("\nTEST 2: HOVER")
print("Throttle:", result["throttle"])
print("Actual thrust:", result["actual_thrust"])
print("Achievable vertical acceleration:",
      result["achievable_vertical_acceleration"])

assert math.isclose(result["throttle"], 0.81, abs_tol=1e-9)
assert math.isclose(result["actual_thrust"], 1620.0, abs_tol=1e-9)
assert math.isclose(
    result["achievable_vertical_acceleration"],
    0.0,
    abs_tol=1e-9
)

print("RESULT: PASS")