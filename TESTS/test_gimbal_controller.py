import math

from control.gimbal_controller import GimbalController
from estimation.estimated_state import EstimatedState
from spacecraft.configuration import SpacecraftConfig


def create_estimated_state(theta=0.0):
    return EstimatedState(
        x=0.0,
        y=100.0,
        vx=0.0,
        vy=0.0,
        theta=theta,
        omega=0.0,
        time=0.0
    )


def run_tests():
    config = SpacecraftConfig()

    controller = GimbalController(
        max_gimbal_angle=config.max_gimbal_angle
    )

    state = create_estimated_state()

    print("=" * 55)
    print("GIMBAL CONTROLLER VALIDATION")
    print("=" * 55)

    # TEST 1: Positive horizontal acceleration
    print("\nTEST 1: POSITIVE HORIZONTAL ACCELERATION")

    result = controller.update(
        desired_horizontal_acceleration=0.5,
        estimated_state=state,
        estimated_mass=1000.0,
        actual_thrust=2000.0
    )

    assert result["gimbal_angle"] > 0
    print("Gimbal angle:", math.degrees(result["gimbal_angle"]))
    print("RESULT: PASS")

    # TEST 2: Negative horizontal acceleration
    print("\nTEST 2: NEGATIVE HORIZONTAL ACCELERATION")

    result = controller.update(
        desired_horizontal_acceleration=-0.5,
        estimated_state=state,
        estimated_mass=1000.0,
        actual_thrust=2000.0
    )

    assert result["gimbal_angle"] < 0
    print("Gimbal angle:", math.degrees(result["gimbal_angle"]))
    print("RESULT: PASS")

    # TEST 3: Gimbal saturation
    print("\nTEST 3: GIMBAL LIMIT")

    result = controller.update(
        desired_horizontal_acceleration=2.0,
        estimated_state=state,
        estimated_mass=1000.0,
        actual_thrust=2000.0
    )

    assert math.isclose(
        abs(result["gimbal_angle"]),
        config.max_gimbal_angle
    )

    assert result["saturated"] is True

    print("Maximum commanded angle:",
          math.degrees(abs(result["gimbal_angle"])))
    print("RESULT: PASS")

    # TEST 4: Tilted spacecraft
    print("\nTEST 4: TILTED SPACECRAFT")

    tilted_state = create_estimated_state(
        theta=math.radians(3.0)
    )

    result = controller.update(
        desired_horizontal_acceleration=0.14,
        estimated_state=tilted_state,
        estimated_mass=1000.0,
        actual_thrust=2000.0
    )

    expected_angle = (
        math.asin(1000.0 * 0.14 / 2000.0)
        - math.radians(3.0)
    )

    assert math.isclose(
        result["gimbal_angle"],
        expected_angle,
        abs_tol=1e-9
    )

    assert result["saturated"] is False

    print("Expected gimbal angle:", math.degrees(expected_angle))
    print("Actual gimbal angle:", math.degrees(result["gimbal_angle"]))
    print("RESULT: PASS")

    # TEST 5: Zero horizontal acceleration
    print("\nTEST 5: ZERO HORIZONTAL ACCELERATION")

    result = controller.update(
        desired_horizontal_acceleration=0.0,
        estimated_state=state,
        estimated_mass=1000.0,
        actual_thrust=2000.0
    )

    assert math.isclose(result["gimbal_angle"], 0.0)
    print("Gimbal angle:", result["gimbal_angle"])
    print("RESULT: PASS")

    # TEST 6: Zero thrust
    print("\nTEST 6: ZERO ENGINE THRUST")

    result = controller.update(
        desired_horizontal_acceleration=0.5,
        estimated_state=state,
        estimated_mass=1000.0,
        actual_thrust=0.0
    )

    assert result["gimbal_angle"] == 0.0
    assert result["achievable_horizontal_acceleration"] == 0.0
    assert result["saturated"] is True

    print("No thrust authority detected.")
    print("RESULT: PASS")

    # TEST 7: Invalid mass
    print("\nTEST 7: INVALID MASS")

    try:
        controller.update(
            desired_horizontal_acceleration=0.5,
            estimated_state=state,
            estimated_mass=0.0,
            actual_thrust=2000.0
        )
        assert False, "Expected ValueError"

    except ValueError:
        print("Invalid mass correctly rejected.")
        print("RESULT: PASS")

    # TEST 8: Reset
    print("\nTEST 8: RESET")

    controller.reset()

    assert controller.last_result is None

    print("Controller reset successfully.")
    print("RESULT: PASS")

    print("\n" + "=" * 55)
    print("GIMBAL CONTROLLER TESTS COMPLETED")
    print("=" * 55)


if __name__ == "__main__":
    run_tests()