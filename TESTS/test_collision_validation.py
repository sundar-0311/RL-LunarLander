import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
import numpy as np

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.landing_gear import (
    calculate_landing_gear,
    detect_ground_contact,
    correct_ground_penetration,
    resolve_multiple_contact_collision,
    evaluate_landing_stability
)


config = SpacecraftConfig()


def run_collision_test(name, state, expected_contacts):

    print("\n" + "=" * 55)
    print(name)
    print("=" * 55)

    geometry = calculate_landing_gear(state, config)

    result = resolve_multiple_contact_collision(
        state=state,
        geometry=geometry,
        config=config,
        restitution=0.1,
        friction_coefficient=0.6,
        max_iterations=100
    )

    print("Collision:", result["collision_occurred"])
    print("Contact count:", result["contact_count"])
    print("Converged:", result["converged"])
    print("Iterations:", result["iterations"])

    print("\nFinal spacecraft velocity:")
    print("VX:", state.vx)
    print("VY:", state.vy)
    print("Omega:", state.omega)

    for contact in result["contacts"]:

        print("\nFoot:", contact["foot"])
        print("Initial velocity:", contact["initial_velocity"])
        print("Final velocity:", contact["final_velocity"])
        print("Normal impulse:", contact["normal_impulse"])
        print("Tangential impulse:", contact["tangential_impulse"])
        print("Maximum friction:", contact["maximum_friction"])

        assert contact["normal_impulse"] >= -1e-8

        assert abs(contact["tangential_impulse"]) <= (
            contact["maximum_friction"] + 1e-7
        )

    assert result["contact_count"] == expected_contacts
    assert result["collision_occurred"]
    assert result["converged"]

    print("\nTEST PASSED")

    return result


# ==================================================
# TEST 1: ASYMMETRIC TWO-FOOT LANDING
# ==================================================

asymmetric_state = SpacecraftState(
    x=0.0,
    y=2.85,
    vx=1.0,
    vy=-3.0,
    theta=0.0,
    omega=0.2,
    fuel=200.0
)

asymmetric_result = run_collision_test(
    "TEST 1: ASYMMETRIC TWO-FOOT LANDING",
    asymmetric_state,
    expected_contacts=2
)

# Both feet approach the ground initially.
for contact in asymmetric_result["contacts"]:
    assert contact["normal_impulse"] > 0


# ==================================================
# TEST 2: SINGLE-FOOT LANDING
# ==================================================

single_foot_state = SpacecraftState(
    x=0.0,
    y=2.85,
    vx=0.0,
    vy=-3.0,
    theta=0.1,
    omega=0.0,
    fuel=200.0
)

single_foot_result = run_collision_test(
    "TEST 2: SINGLE-FOOT LANDING",
    single_foot_state,
    expected_contacts=1
)

assert single_foot_result["contacts"][0]["normal_impulse"] > 0


# ==================================================
# TEST 3: FRICTION-LIMITED LANDING
# ==================================================

friction_state = SpacecraftState(
    x=0.0,
    y=2.85,
    vx=20.0,
    vy=-3.0,
    theta=0.0,
    omega=0.0,
    fuel=200.0
)

friction_result = run_collision_test(
    "TEST 3: FRICTION-LIMITED LANDING",
    friction_state,
    expected_contacts=2
)

friction_was_limited = any(
    np.isclose(
        abs(contact["tangential_impulse"]),
        contact["maximum_friction"],
        atol=1e-6
    )
    for contact in friction_result["contacts"]
)

assert friction_was_limited

print("\n" + "=" * 55)
print("ALL COLLISION VALIDATION TESTS COMPLETED")
print("=" * 55)

# ==================================================
# TEST 4: PENETRATION CORRECTION
# ==================================================

print("\n" + "=" * 55)
print("TEST 4: PENETRATION CORRECTION")
print("=" * 55)


# --------------------------------------------------
# CASE 1: NO PENETRATION
# --------------------------------------------------

no_penetration_state = SpacecraftState(
    x=0.0,
    y=5.0,
    vx=0.0,
    vy=0.0,
    theta=0.0,
    omega=0.0,
    fuel=200.0
)

original_y = no_penetration_state.y

result = correct_ground_penetration(
    no_penetration_state,
    config
)

assert not result["corrected"]
assert no_penetration_state.y == original_y

print("Case 1 PASSED: No penetration.")


# --------------------------------------------------
# CASE 2: SMALL PENETRATION WITHIN SLOP
# --------------------------------------------------

small_penetration_state = SpacecraftState(
    x=0.0,
    y=2.84,
    vx=0.0,
    vy=0.0,
    theta=0.0,
    omega=0.0,
    fuel=200.0
)

small_geometry = calculate_landing_gear(
    small_penetration_state,
    config
)

small_contact = detect_ground_contact(
    small_geometry,
    config
)

small_depth = max(
    small_contact["left_penetration"],
    small_contact["right_penetration"]
)

result = correct_ground_penetration(
    small_penetration_state,
    config,
    slop=0.01
)

if small_depth <= 0.01:
    assert not result["corrected"]
    print("Case 2 PASSED: Penetration within tolerance.")
else:
    assert result["corrected"]
    print("Case 2 PASSED: Penetration exceeded tolerance and was corrected.")


# --------------------------------------------------
# CASE 3: SIGNIFICANT PENETRATION
# --------------------------------------------------

deep_penetration_state = SpacecraftState(
    x=0.0,
    y=2.50,
    vx=0.0,
    vy=0.0,
    theta=0.0,
    omega=0.0,
    fuel=200.0
)

geometry_before = calculate_landing_gear(
    deep_penetration_state,
    config
)

contact_before = detect_ground_contact(
    geometry_before,
    config
)

penetration_before = max(
    contact_before["left_penetration"],
    contact_before["right_penetration"]
)

result = correct_ground_penetration(
    deep_penetration_state,
    config
)

geometry_after = calculate_landing_gear(
    deep_penetration_state,
    config
)

contact_after = detect_ground_contact(
    geometry_after,
    config
)

penetration_after = max(
    contact_after["left_penetration"],
    contact_after["right_penetration"]
)

print("Penetration before:", penetration_before)
print("Correction applied:", result["correction"])
print("Penetration after:", penetration_after)

assert result["corrected"]
assert penetration_after < penetration_before

print("Case 3 PASSED: Significant penetration reduced.")


print("\nPENETRATION CORRECTION TESTS PASSED")

# ==================================================
# TEST 5: LANDING STABILITY DETECTION
# ==================================================

print("\n" + "=" * 55)
print("TEST 5: LANDING STABILITY DETECTION")
print("=" * 55)


def check_landing(name, state, expected_status):

    geometry = calculate_landing_gear(state, config)

    result = evaluate_landing_stability(
        state,
        geometry,
        config
    )

    print(f"\n{name}")
    print("Status:", result["status"])
    print("Both feet grounded:", result["both_feet_grounded"])
    print("Vertical speed safe:", result["vertical_speed_safe"])
    print("Horizontal speed safe:", result["horizontal_speed_safe"])
    print("Angular velocity safe:", result["angular_velocity_safe"])
    print("Tilt safe:", result["tilt_safe"])

    assert result["status"] == expected_status

    print("PASSED")


# --------------------------------------------------
# CASE 1: AIRBORNE
# --------------------------------------------------

airborne_state = SpacecraftState(
    x=0.0,
    y=5.0,
    vx=0.0,
    vy=-0.5,
    theta=0.0,
    omega=0.0,
    fuel=200.0
)

check_landing(
    "CASE 1: AIRBORNE SPACECRAFT",
    airborne_state,
    "AIRBORNE"
)


# --------------------------------------------------
# CASE 2: UNSTABLE CONTACT
# --------------------------------------------------

unstable_state = SpacecraftState(
    x=0.0,
    y=2.85,
    vx=3.0,
    vy=-1.0,
    theta=0.0,
    omega=0.0,
    fuel=200.0
)

check_landing(
    "CASE 2: UNSTABLE LANDING",
    unstable_state,
    "UNSTABLE_CONTACT"
)


# --------------------------------------------------
# CASE 3: SAFE LANDING
# --------------------------------------------------

safe_state = SpacecraftState(
    x=0.0,
    y=2.85,
    vx=0.0,
    vy=0.0,
    theta=0.0,
    omega=0.0,
    fuel=200.0
)

check_landing(
    "CASE 3: SAFE LANDING",
    safe_state,
    "SAFE_LANDING"
)


print("\nALL LANDING STABILITY TESTS PASSED")

