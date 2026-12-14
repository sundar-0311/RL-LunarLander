from control.altitude_controller import AltitudeController

from estimation.estimated_state import EstimatedState


def create_estimated_state(y):

    return EstimatedState(
        x=0.0,
        y=y,
        vx=0.0,
        vy=0.0,
        theta=0.0,
        omega=0.0,
        time=0.0
    )


def test_climb_command():

    controller = AltitudeController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    state = create_estimated_state(500.0)

    output = controller.update(
        target_altitude=1000.0,
        estimated_state=state,
        dt=0.02
    )

    assert output > 0

    print("CLIMB COMMAND TEST: PASS")


def test_descent_command():

    controller = AltitudeController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    state = create_estimated_state(1000.0)

    output = controller.update(
        target_altitude=500.0,
        estimated_state=state,
        dt=0.02
    )

    assert output < 0

    print("DESCENT COMMAND TEST: PASS")


def test_target_altitude():

    controller = AltitudeController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    state = create_estimated_state(500.0)

    output = controller.update(
        target_altitude=500.0,
        estimated_state=state,
        dt=0.02
    )

    assert output == 0.0

    print("TARGET ALTITUDE TEST: PASS")


def test_output_saturation():

    controller = AltitudeController(
        kp=10.0,
        ki=0.0,
        kd=0.0,
        max_climb_velocity=15.0,
        max_descent_velocity=10.0
    )

    state = create_estimated_state(0.0)

    output = controller.update(
        target_altitude=1000.0,
        estimated_state=state,
        dt=0.02
    )

    assert output == 15.0

    print("OUTPUT SATURATION TEST: PASS")


def test_ground_reference():

    controller = AltitudeController(
        kp=1.0,
        ki=0.0,
        kd=0.0,
        max_climb_velocity=100.0,
        max_descent_velocity=100.0
    )

    state = create_estimated_state(150.0)

    output = controller.update(
        target_altitude=50.0,
        estimated_state=state,
        dt=0.02,
        ground_y=50.0
    )

    assert controller.current_altitude == 100.0

    assert controller.altitude_error == -50.0

    assert output == -50.0

    print("GROUND REFERENCE TEST: PASS")


def test_invalid_timestep():

    controller = AltitudeController(
        kp=1.0,
        ki=0.0,
        kd=0.0
    )

    state = create_estimated_state(100.0)

    try:

        controller.update(
            target_altitude=200.0,
            estimated_state=state,
            dt=0.0
        )

    except ValueError:

        print("INVALID TIMESTEP TEST: PASS")

        return

    raise AssertionError(
        "Invalid timestep was not rejected."
    )


def test_reset():

    controller = AltitudeController(
        kp=1.0,
        ki=1.0,
        kd=1.0
    )

    state = create_estimated_state(100.0)

    controller.update(
        target_altitude=200.0,
        estimated_state=state,
        dt=0.02
    )

    controller.reset()

    assert controller.pid.integral == 0.0

    assert controller.target_altitude is None

    assert controller.desired_vertical_velocity == 0.0

    print("RESET TEST: PASS")


if __name__ == "__main__":

    print("=" * 45)
    print("ALTITUDE CONTROLLER VALIDATION")
    print("=" * 45)

    test_climb_command()

    test_descent_command()

    test_target_altitude()

    test_output_saturation()

    test_ground_reference()

    test_invalid_timestep()

    test_reset()

    print("\nALL ALTITUDE CONTROLLER TESTS PASSED")