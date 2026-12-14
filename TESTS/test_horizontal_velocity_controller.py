from estimation.estimated_state import EstimatedState

from control.horizontal_velocity_controller import (
    HorizontalVelocityController
)


def test_reduce_rightward_velocity():

    controller = HorizontalVelocityController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    estimated_state = EstimatedState(
        vx=3.0
    )

    output = controller.update(
        target_velocity=-5.0,
        estimated_state=estimated_state,
        dt=0.02
    )

    assert output < 0

    print("REDUCE RIGHTWARD VELOCITY TEST: PASS")


def test_increase_rightward_velocity():

    controller = HorizontalVelocityController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    estimated_state = EstimatedState(
        vx=0.0
    )

    output = controller.update(
        target_velocity=5.0,
        estimated_state=estimated_state,
        dt=0.02
    )

    assert output > 0

    print("INCREASE RIGHTWARD VELOCITY TEST: PASS")


def test_leftward_acceleration():

    controller = HorizontalVelocityController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    estimated_state = EstimatedState(
        vx=0.0
    )

    output = controller.update(
        target_velocity=-4.0,
        estimated_state=estimated_state,
        dt=0.02
    )

    assert output < 0

    print("LEFTWARD ACCELERATION TEST: PASS")


def test_velocity_target():

    controller = HorizontalVelocityController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    estimated_state = EstimatedState(
        vx=5.0
    )

    output = controller.update(
        target_velocity=5.0,
        estimated_state=estimated_state,
        dt=0.02
    )

    assert output == 0.0

    print("VELOCITY TARGET TEST: PASS")


def test_acceleration_saturation():

    controller = HorizontalVelocityController(
        kp=10.0,
        ki=0.0,
        kd=0.0,
        max_acceleration=4.0,
        max_deceleration=3.0
    )

    estimated_state = EstimatedState(
        vx=100.0
    )

    output = controller.update(
        target_velocity=0.0,
        estimated_state=estimated_state,
        dt=0.02
    )

    assert output == -3.0

    print("ACCELERATION SATURATION TEST: PASS")


def test_invalid_timestep():

    controller = HorizontalVelocityController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    estimated_state = EstimatedState(
        vx=0.0
    )

    try:

        controller.update(
            target_velocity=5.0,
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

    controller = HorizontalVelocityController(
        kp=0.5,
        ki=0.1,
        kd=0.0
    )

    estimated_state = EstimatedState(
        vx=0.0
    )

    controller.update(
        target_velocity=5.0,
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
    print("HORIZONTAL VELOCITY CONTROLLER VALIDATION")
    print("=" * 55)

    test_reduce_rightward_velocity()

    test_increase_rightward_velocity()

    test_leftward_acceleration()

    test_velocity_target()

    test_acceleration_saturation()

    test_invalid_timestep()

    test_reset()

    print("\nALL HORIZONTAL VELOCITY TESTS PASSED")


if __name__ == "__main__":

    run_tests()