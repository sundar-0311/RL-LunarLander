from estimation.estimated_state import EstimatedState

from control.horizontal_position_controller import (
    HorizontalPositionController
)


def test_move_left():

    controller = HorizontalPositionController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    estimated_state = EstimatedState(
        x=10.0
    )

    output = controller.update(
        target_position=0.0,
        estimated_state=estimated_state,
        dt=0.02
    )

    assert output < 0

    print("MOVE LEFT TEST: PASS")


def test_move_right():

    controller = HorizontalPositionController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    estimated_state = EstimatedState(
        x=0.0
    )

    output = controller.update(
        target_position=10.0,
        estimated_state=estimated_state,
        dt=0.02
    )

    assert output > 0

    print("MOVE RIGHT TEST: PASS")


def test_reach_target():

    controller = HorizontalPositionController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    estimated_state = EstimatedState(
        x=50.0
    )

    output = controller.update(
        target_position=50.0,
        estimated_state=estimated_state,
        dt=0.02
    )

    assert output == 0.0

    print("TARGET POSITION TEST: PASS")


def test_velocity_saturation():

    controller = HorizontalPositionController(
        kp=10.0,
        ki=0.0,
        kd=0.0,
        max_horizontal_velocity=15.0
    )

    estimated_state = EstimatedState(
        x=100.0
    )

    output = controller.update(
        target_position=0.0,
        estimated_state=estimated_state,
        dt=0.02
    )

    assert output == -15.0

    print("VELOCITY SATURATION TEST: PASS")


def test_invalid_timestep():

    controller = HorizontalPositionController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    estimated_state = EstimatedState(
        x=10.0
    )

    try:

        controller.update(
            target_position=0.0,
            estimated_state=estimated_state,
            dt=0.0
        )

    except ValueError:

        print("INVALID TIMESTEP TEST: PASS")

        return

    raise AssertionError(
        "Controller should reject invalid timestep."
    )


def test_reset():

    controller = HorizontalPositionController(
        kp=0.5,
        ki=0.1,
        kd=0.0
    )

    estimated_state = EstimatedState(
        x=100.0
    )

    controller.update(
        target_position=0.0,
        estimated_state=estimated_state,
        dt=0.02
    )

    controller.reset()

    assert controller.pid.integral == 0.0

    assert controller.pid.previous_error is None

    assert controller.pid.output == 0.0

    print("RESET TEST: PASS")


def run_tests():

    print("=" * 55)
    print("HORIZONTAL POSITION CONTROLLER VALIDATION")
    print("=" * 55)

    test_move_left()

    test_move_right()

    test_reach_target()

    test_velocity_saturation()

    test_invalid_timestep()

    test_reset()

    print("\nALL HORIZONTAL POSITION TESTS PASSED")


if __name__ == "__main__":

    run_tests()