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


def run_step(state):
    return simulation_step(
        state,
        config,
        throttle=0.0,
        enable_ground_contact=True
    )


print("=" * 64)
print("UNIFIED LANDING CLASSIFICATION TESTS")
print("=" * 64)


# ============================================================
# TEST 1: AIRBORNE SPACECRAFT
# ============================================================

print("\nTEST 1: AIRBORNE SPACECRAFT")

state = create_state(y=100.0)
result = run_step(state)

print("Ground contact:",
      result["ground_contact_diagnostics"]["contact"]["any_contact"])
print("Landing classification:", result["landing_classification"])

assert result["ground_contact_diagnostics"]["contact"]["any_contact"] is False
assert result["landing_classification"] is None

print("TEST 1 PASSED")


# ============================================================
# TEST 2: SAFE LANDING
# ============================================================

print("\nTEST 2: SAFE LANDING")

state = create_state(
    y=GROUND_CONTACT_HEIGHT + 0.005,
    vy=-0.5
)

result = run_step(state)

diagnostics = result["ground_contact_diagnostics"]

print("Impact status:", diagnostics["impact"]["status"])
print("Collision occurred:", diagnostics["collision"]["collision_occurred"])
print("Final stability:", diagnostics["landing_stability"]["status"])
print("Final classification:", result["landing_classification"])

assert diagnostics["impact"]["crashed"] is False
assert diagnostics["collision"]["collision_occurred"] is True
assert diagnostics["landing_stability"]["status"] == "SAFE_LANDING"
assert result["landing_classification"] == "SAFE_LANDING"

print("TEST 2 PASSED")


# ============================================================
# TEST 3: CRASH-LEVEL IMPACT, LOW POST-COLLISION SPEED
# ============================================================

print("\nTEST 3: CRASH-LEVEL IMPACT")

state = create_state(
    y=GROUND_CONTACT_HEIGHT + 0.05,
    vy=-3.0
)

result = run_step(state)

diagnostics = result["ground_contact_diagnostics"]

print("Incoming impact speed:",
      diagnostics["impact"]["maximum_vertical_impact_speed"])
print("Impact status:", diagnostics["impact"]["status"])
print("Post-collision vertical velocity:", state.vy)
print("Final stability:", diagnostics["landing_stability"]["status"])
print("Final classification:", result["landing_classification"])

assert diagnostics["impact"]["crashed"] is True
assert diagnostics["collision"]["collision_occurred"] is True
assert diagnostics["landing_stability"]["status"] == "SAFE_LANDING"
assert result["landing_classification"] == "CRASHED"

print("TEST 3 PASSED")


# ============================================================
# TEST 4: UNSTABLE FINAL CONTACT
# ============================================================

print("\nTEST 4: UNSTABLE FINAL CONTACT")

state = create_state(
    y=GROUND_CONTACT_HEIGHT + 0.005,
    vx=1.5,
    vy=-0.5,
    omega=0.18
)

result = run_step(state)

diagnostics = result["ground_contact_diagnostics"]

print("Maximum horizontal contact speed:",
      diagnostics["impact"]["maximum_horizontal_contact_speed"])
print("Incoming impact status:", diagnostics["impact"]["status"])
print("Final horizontal velocity:", state.vx)
print("Final angular velocity:", state.omega)
print("Final stability:", diagnostics["landing_stability"]["status"])
print("Final classification:", result["landing_classification"])

assert diagnostics["impact"]["crashed"] is False
assert diagnostics["landing_stability"]["status"] == "UNSTABLE_CONTACT"
assert result["landing_classification"] == "UNSTABLE_CONTACT"

print("TEST 4 PASSED")


# ============================================================
# FINAL RESULT
# ============================================================

print("\n" + "=" * 64)
print("ALL LANDING CLASSIFICATION TESTS PASSED")
print("=" * 64)
