from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig

from physics.landing_gear import (
    calculate_landing_gear,
    evaluate_impact_severity
)

config = SpacecraftConfig()


def create_state(y, vx=0.0, vy=0.0, theta=0.0, omega=0.0):
    return SpacecraftState(
        x=0.0,
        y=y,
        vx=vx,
        vy=vy,
        theta=theta,
        omega=omega,
        fuel=config.initial_fuel
    )


GROUND_HEIGHT = (
    config.ground_height + abs(config.landing_foot_center_y)
)

print("=" * 55)
print("IMPACT SEVERITY TESTS")
print("=" * 55)


# TEST 1: SAFE VERTICAL IMPACT
state = create_state(
    y=GROUND_HEIGHT,
    vy=-1.0
)

geometry = calculate_landing_gear(state, config)

result = evaluate_impact_severity(state, geometry, config)

assert result["crashed"] is False
assert result["maximum_vertical_impact_speed"] <= 2.0

print("\nTEST 1 PASSED: Safe vertical impact")


# TEST 2: EXCESSIVE VERTICAL IMPACT
state = create_state(
    y=GROUND_HEIGHT,
    vy=-5.0
)

geometry = calculate_landing_gear(state, config)

result = evaluate_impact_severity(state, geometry, config)

assert result["crashed"] is True
assert "EXCESSIVE_VERTICAL_IMPACT_SPEED" in result["reasons"]

print("TEST 2 PASSED: Excessive vertical impact")


# TEST 3: EXCESSIVE HORIZONTAL IMPACT
state = create_state(
    y=GROUND_HEIGHT,
    vx=3.0,
    vy=-1.0
)

geometry = calculate_landing_gear(state, config)

result = evaluate_impact_severity(state, geometry, config)

assert result["crashed"] is True
assert "EXCESSIVE_HORIZONTAL_IMPACT_SPEED" in result["reasons"]

print("TEST 3 PASSED: Excessive horizontal impact")


# TEST 4: EXCESSIVE ANGULAR VELOCITY
state = create_state(
    y=GROUND_HEIGHT,
    vy=-1.0,
    omega=0.5
)

geometry = calculate_landing_gear(state, config)

result = evaluate_impact_severity(state, geometry, config)

assert result["crashed"] is True
assert "EXCESSIVE_ANGULAR_VELOCITY" in result["reasons"]

print("TEST 4 PASSED: Excessive angular velocity")


# TEST 5: EXCESSIVE TILT
state = create_state(
    y=GROUND_HEIGHT,
    vy=-1.0,
    theta=10.0 * 3.141592653589793 / 180.0
)

geometry = calculate_landing_gear(state, config)

result = evaluate_impact_severity(state, geometry, config)

assert result["crashed"] is True
assert "EXCESSIVE_TILT" in result["reasons"]

print("TEST 5 PASSED: Excessive spacecraft tilt")


print("\n" + "=" * 55)
print("ALL IMPACT SEVERITY TESTS PASSED")
print("=" * 55)