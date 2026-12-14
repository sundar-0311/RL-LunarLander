import math

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from physics.integrator import simulation_step


config = SpacecraftConfig()

GROUND_CONTACT_HEIGHT = (
    config.ground_height
    + abs(config.landing_foot_center_y)
)


def create_state(
    y=100.0,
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
        fuel=config.initial_fuel
    )


print("=" * 60)
print("GROUND CONTACT INTEGRATION TESTS")
print("=" * 60)


# =====================================================
# TEST 1: AIRBORNE SPACECRAFT
# =====================================================

print("\nTEST 1: AIRBORNE SPACECRAFT")

state = create_state(y=100.0)

result = simulation_step(
    state,
    config,
    throttle=0.0,
    enable_ground_contact=True
)

contact_data = result["ground_contact_diagnostics"]

print("Altitude:", state.y)
print("Ground contact:", contact_data["contact"]["any_contact"])
print("Collision:", contact_data["collision"])

assert contact_data is not None
assert contact_data["contact"]["any_contact"] is False
assert contact_data["collision"] is None

print("TEST 1 PASSED")


# =====================================================
# TEST 2: DESCENDING SPACECRAFT IMPACT
# =====================================================

print("\nTEST 2: DESCENDING SPACECRAFT IMPACT")

state = create_state(
    y=GROUND_CONTACT_HEIGHT + 0.05,
    vy=-3.0
)

result = simulation_step(
    state,
    config,
    throttle=0.0,
    enable_ground_contact=True
)

contact_data = result["ground_contact_diagnostics"]
collision = contact_data["collision"]

print("Final altitude:", state.y)
print("Final vertical velocity:", state.vy)
print("Ground contact:", contact_data["contact"]["any_contact"])

if collision is not None:
    print("Collision occurred:", collision["collision_occurred"])
    print("Solver converged:", collision["converged"])
    print("Iterations:", collision["iterations"])

assert contact_data["contact"]["any_contact"] is True
assert collision is not None
assert collision["collision_occurred"] is True
assert collision["converged"] is True

print("TEST 2 PASSED")


# =====================================================
# TEST 3: SIMULTANEOUS TWO-FOOT LANDING
# =====================================================

print("\nTEST 3: SIMULTANEOUS TWO-FOOT LANDING")

state = create_state(
    y=GROUND_CONTACT_HEIGHT + 0.05,
    vy=-3.0
)

result = simulation_step(
    state,
    config,
    throttle=0.0,
    enable_ground_contact=True
)

contact_data = result["ground_contact_diagnostics"]
collision = contact_data["collision"]

print("Left foot contact:",
      contact_data["contact"]["left_contact"])

print("Right foot contact:",
      contact_data["contact"]["right_contact"])

print("Contact count:",
      collision["contact_count"])

print("Solver converged:", collision["converged"])

assert contact_data["contact"]["both_feet_contact"] is True
assert collision["contact_count"] == 2
assert collision["converged"] is True

print("TEST 3 PASSED")


# =====================================================
# TEST 4: GROUND PENETRATION CORRECTION
# =====================================================

print("\nTEST 4: GROUND PENETRATION CORRECTION")

state = create_state(
    y=GROUND_CONTACT_HEIGHT - 0.15,
    vy=0.0
)

initial_y = state.y

result = simulation_step(
    state,
    config,
    throttle=0.0,
    enable_ground_contact=True
)

contact_data = result["ground_contact_diagnostics"]
correction = contact_data["penetration_correction"]

print("Initial altitude:", initial_y)
print("Final altitude:", state.y)

print("Correction applied:", correction["corrected"])
print("Penetration:", correction["penetration"])
print("Position correction:", correction["correction"])

assert correction["corrected"] is True
assert correction["correction"] > 0
assert state.y > initial_y

print("TEST 4 PASSED")


# =====================================================
# FINAL RESULT
# =====================================================

print("\n" + "=" * 60)
print("ALL GROUND CONTACT INTEGRATION TESTS PASSED")
print("=" * 60)