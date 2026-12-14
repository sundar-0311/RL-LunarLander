import math

from control.desired_attitude_controller import (
    DesiredAttitudeController
)

from estimation.estimated_state import EstimatedState


def create_state(theta=0.0):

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

    max_tilt = math.radians(15.0)

    controller = DesiredAttitudeController(max_tilt)

    state = create_state()

    print("=" * 60)
    print("DESIRED ATTITUDE CONTROLLER VALIDATION")
    print("=" * 60)

    # TEST 1: Positive thrust angle
    print("\nTEST 1: POSITIVE THRUST ANGLE")

    result = controller.update(
        desired_thrust_angle=math.radians(10),
        estimated_state=state
    )

    assert math.isclose(
        result["desired_attitude"],
        math.radians(10)
    )

    print("Desired attitude:",
          math.degrees(result["desired_attitude"]))
    print("RESULT: PASS")

    # TEST 2: Negative thrust angle
    print("\nTEST 2: NEGATIVE THRUST ANGLE")

    result = controller.update(
        desired_thrust_angle=math.radians(-10),
        estimated_state=state
    )

    assert math.isclose(
        result["desired_attitude"],
        math.radians(-10)
    )

    print("Desired attitude:",
          math.degrees(result["desired_attitude"]))
    print("RESULT: PASS")

    # TEST 3: Positive attitude saturation
    print("\nTEST 3: POSITIVE ATTITUDE LIMIT")

    result = controller.update(
        desired_thrust_angle=math.radians(30),
        estimated_state=state
    )

    assert math.isclose(
        result["desired_attitude"],
        max_tilt
    )

    assert result["attitude_saturated"]

    print("Desired attitude:",
          math.degrees(result["desired_attitude"]))
    print("Remaining gimbal angle:",
          math.degrees(result["required_gimbal_angle"]))
    print("RESULT: PASS")

    # TEST 4: Negative attitude saturation
    print("\nTEST 4: NEGATIVE ATTITUDE LIMIT")

    result = controller.update(
        desired_thrust_angle=math.radians(-30),
        estimated_state=state
    )

    assert math.isclose(
        result["desired_attitude"],
        -max_tilt
    )

    assert result["attitude_saturated"]

    print("Desired attitude:",
          math.degrees(result["desired_attitude"]))
    print("RESULT: PASS")

    # TEST 5: Zero thrust angle
    print("\nTEST 5: ZERO THRUST ANGLE")

    result = controller.update(
        desired_thrust_angle=0.0,
        estimated_state=state
    )

    assert math.isclose(result["desired_attitude"], 0.0)
    assert math.isclose(result["required_gimbal_angle"], 0.0)

    print("Desired attitude:", result["desired_attitude"])
    print("RESULT: PASS")

    # TEST 6: Existing spacecraft orientation
    print("\nTEST 6: CURRENT ATTITUDE ERROR")

    state = create_state(theta=math.radians(5))

    result = controller.update(
        desired_thrust_angle=math.radians(10),
        estimated_state=state
    )

    expected_error = math.radians(5)

    assert math.isclose(
        result["attitude_error"],
        expected_error
    )

    print("Attitude error:",
          math.degrees(result["attitude_error"]))
    print("RESULT: PASS")

    # TEST 7: Invalid input
    print("\nTEST 7: INVALID INPUT")

    try:
        controller.update(
            desired_thrust_angle=float("nan"),
            estimated_state=state
        )

        assert False, "Expected ValueError"

    except ValueError:
        print("Invalid input correctly rejected.")
        print("RESULT: PASS")

    # TEST 8: Reset
    print("\nTEST 8: RESET")

    controller.reset()

    assert controller.last_result is None

    print("Controller reset successfully.")
    print("RESULT: PASS")

    print("\n" + "=" * 60)
    print("DESIRED ATTITUDE CONTROLLER TESTS COMPLETED")
    print("=" * 60)


if __name__ == "__main__":
    run_tests()