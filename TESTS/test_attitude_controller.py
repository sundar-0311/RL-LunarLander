from types import SimpleNamespace

from control.attitude_controller import AttitudeController


def create_controller():

    return AttitudeController(
        angle_kp=2.0,
        angle_ki=0.0,
        angle_kd=0.0,

        rate_kp=3.0,
        rate_ki=0.0,
        rate_kd=0.0,

        max_angular_velocity=1.0,
        max_angular_acceleration=2.0
    )


def create_state(theta=0.0, omega=0.0):

    return SimpleNamespace(
        theta=theta,
        omega=omega
    )


def test_correct_clockwise_tilt():

    controller = create_controller()

    state = create_state(
        theta=0.2,
        omega=0.0
    )

    output = controller.update(
        target_angle=0.0,
        estimated_state=state,
        dt=0.02
    )

    assert output < 0

    print("CLOCKWISE TILT CORRECTION: PASS")


def test_correct_anticlockwise_tilt():

    controller = create_controller()

    state = create_state(
        theta=-0.2,
        omega=0.0
    )

    output = controller.update(
        target_angle=0.0,
        estimated_state=state,
        dt=0.02
    )

    assert output > 0

    print("ANTICLOCKWISE TILT CORRECTION: PASS")


def test_reduce_clockwise_rotation():

    controller = create_controller()

    state = create_state(
        theta=0.0,
        omega=0.5
    )

    output = controller.update(
        target_angle=0.0,
        estimated_state=state,
        dt=0.02
    )

    assert output < 0

    print("CLOCKWISE ROTATION DAMPING: PASS")


def test_reduce_anticlockwise_rotation():

    controller = create_controller()

    state = create_state(
        theta=0.0,
        omega=-0.5
    )

    output = controller.update(
        target_angle=0.0,
        estimated_state=state,
        dt=0.02
    )

    assert output > 0

    print("ANTICLOCKWISE ROTATION DAMPING: PASS")


def test_acceleration_saturation():

    controller = create_controller()

    state = create_state(
        theta=10.0,
        omega=0.0
    )

    output = controller.update(
        target_angle=0.0,
        estimated_state=state,
        dt=0.02
    )

    assert -2.0 <= output <= 2.0

    print("ACCELERATION SATURATION: PASS")


def test_angle_wrapping():

    controller = create_controller()

    state = create_state(
        theta=6.383185307179586,
        omega=0.0
    )

    output = controller.update(
        target_angle=0.0,
        estimated_state=state,
        dt=0.02
    )

    assert output < 0

    print("ANGLE WRAPPING: PASS")


def test_reset():

    controller = create_controller()

    state = create_state(
        theta=0.2,
        omega=0.1
    )

    controller.update(
        target_angle=0.0,
        estimated_state=state,
        dt=0.02
    )

    controller.reset()

    assert controller.angle_pid.integral == 0
    assert controller.rate_pid.integral == 0

    print("RESET: PASS")


if __name__ == "__main__":

    print("=" * 55)
    print("ATTITUDE CONTROLLER VALIDATION")
    print("=" * 55)

    test_correct_clockwise_tilt()
    test_correct_anticlockwise_tilt()
    test_reduce_clockwise_rotation()
    test_reduce_anticlockwise_rotation()
    test_acceleration_saturation()
    test_angle_wrapping()
    test_reset()

    print("\nALL ATTITUDE CONTROLLER TESTS PASSED")