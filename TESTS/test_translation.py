# ============================================
# TRANSLATIONAL PHYSICS TEST
# PHASE 6.6.2
# ============================================

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig

from physics.translation import update_translation

import math


print("=" * 50)
print("TRANSLATIONAL PHYSICS ENGINE TEST")
print("=" * 50)


# ============================================
# INITIALIZE SPACECRAFT
# ============================================

config = SpacecraftConfig()

state = SpacecraftState(
    x=0.0,
    y=100.0,
    vx=0.0,
    vy=0.0,
    theta=0.0,
    omega=0.0,
    fuel=200.0,
    time=0.0
)


# ============================================
# EXPERIMENT 1: VERTICAL THRUST
# ============================================

print("\nEXPERIMENT 1: VERTICAL THRUST")

result = update_translation(
    state,
    config,
    thrust=2000.0,
    thrust_angle=0.0
)

print("Mass:", result["mass"])
print("Vertical Thrust:", result["thrust_y"])

print("Vertical Acceleration:", result["ay"])
print("Horizontal Acceleration:", result["ax"])
print("Position:", state.x, state.y)
print("Velocity:", state.vx, state.vy)


# ============================================
# EXPERIMENT 2: HORIZONTAL THRUST
# ============================================

print("\nEXPERIMENT 2: HORIZONTAL THRUST")

state = SpacecraftState(
    y=100.0,
    fuel=200.0
)

result = update_translation(
    state,
    config,
    thrust=2000.0,
    thrust_angle=math.pi / 2
)

print("Horizontal Thrust:", result["thrust_x"])
print("Vertical Thrust:", result["thrust_y"])
print("Horizontal Acceleration:", result["ax"])
print("Vertical Acceleration:", result["ay"])


# ============================================
# EXPERIMENT 3: GRAVITY WITHOUT THRUST
# ============================================

print("\nEXPERIMENT 3: GRAVITY WITHOUT THRUST")

state = SpacecraftState(
    y=100.0,
    fuel=200.0
)

result = update_translation(
    state,
    config,
    thrust=0.0,
    thrust_angle=0.0
)

print("Gravity Force:", result["gravity_force_y"])
print("Vertical Acceleration:", result["ay"])
print("Vertical Velocity:", state.vy)
print("Vertical Position:", state.y)


# ============================================
# EXPERIMENT 4: NUMERICAL VALIDATION
# ============================================

print("\nEXPERIMENT 4: NUMERICAL VALIDATION")

state = SpacecraftState(
    y=100.0,
    fuel=200.0
)

result = update_translation(
    state,
    config,
    thrust=2000.0,
    thrust_angle=math.radians(30)
)

expected_ax = 1.0

expected_ay = (
    2000.0 * math.cos(math.radians(30))
    / 1000.0
    - config.lunar_gravity
)

assert math.isclose(
    result["ax"],
    expected_ax,
    rel_tol=1e-9
)

assert math.isclose(
    result["ay"],
    expected_ay,
    rel_tol=1e-9
)

print("Expected Ax:", expected_ax)
print("Actual Ax:", result["ax"])
print("Expected Ay:", expected_ay)
print("Actual Ay:", result["ay"])
print("Numerical validation PASSED")



print("\nEXPERIMENT 5: HORIZONTAL VELOCITY PRESERVATION")

state = SpacecraftState(x=0, y=100, vx=10, vy=0, fuel=200)

update_translation(
    state,
    config,
    thrust=0,
    thrust_angle=0
)

print("Expected horizontal velocity: 10.0")
print("Actual horizontal velocity:", state.vx)
print("Expected horizontal position: 0.2")
print("Actual horizontal position:", state.x)

print("\nEXPERIMENT 6: DOWNWARD VELOCITY")

state = SpacecraftState(x=0, y=100, vx=0, vy=-5, fuel=200)

update_translation(
    state,
    config,
    thrust=0,
    thrust_angle=0
)

print("Expected vertical velocity: -5.0324")
print("Actual vertical velocity:", state.vy)
print("Expected vertical position: 99.899352")
print("Actual vertical position:", state.y)
