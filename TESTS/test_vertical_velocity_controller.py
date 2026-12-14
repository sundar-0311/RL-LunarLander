from control.vertical_velocity_controller import (
    VerticalVelocityController
)

from estimation.estimated_state import EstimatedState


def create_estimated_state(vy):

    return EstimatedState(
        x=0.0,
        y=500.0,
        vx=0.0,
        vy=vy,
        theta=0.0,
        omega=0.0,
        time=0.0
    )


def test_reduce_descent_velocity():

    controller = VerticalVelocityController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    state = create_estimated_state(-30.0)

    output = controller.update(
        target_velocity=-5.0,
        estimated_state=state,
        dt=0.02
    )

    assert output > 0

    print("REDUCE DESCENT VELOCITY TEST: PASS")


def test_increase_descent_velocity():

    controller = VerticalVelocityController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    state = create_estimated_state(-5.0)

    output = controller.update(
        target_velocity=-20.0,
        estimated_state=state,
        dt=0.02
    )

    assert output < 0

    print("INCREASE DESCENT VELOCITY TEST: PASS")


def test_upward_acceleration():

    controller = VerticalVelocityController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    state = create_estimated_state(0.0)

    output = controller.update(
        target_velocity=10.0,
        estimated_state=state,
        dt=0.02
    )

    assert output > 0

    print("UPWARD ACCELERATION TEST: PASS")


def test_velocity_reached():

    controller = VerticalVelocityController(
        kp=0.5,
        ki=0.0,
        kd=0.0
    )

    state = create_estimated_state(-5.0)

    output = controller.update(
        target_velocity=-5.0,
        estimated_state=state,
        dt=0.02
    )

    assert output == 0.0

    print("VELOCITY TARGET TEST: PASS")


def test_acceleration_saturation():

    controller = VerticalVelocityController(
        kp=10.0,
        ki=0.0,
        kd=0.0,
        max_upward_acceleration=3.0,
        max_downward_acceleration=4.0
    )

    state = create_estimated_state(-50.0)

    output = controller.update(
        target_velocity=50.0,
        estimated_state=state,
        dt=0.02
    )

    assert output == 3.0

    print("ACCELERATION SATURATION TEST: PASS")


def test_invalid_timestep():

    controller = VerticalVelocityController(
        kp=1.0,
        ki=0.0,
        kd=0.0
    )

    state = create_estimated_state(-10.0)

    try:

        controller.update(
            target_velocity=-5.0,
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

    controller = VerticalVelocityController(
        kp=1.0,
        ki=1.0,
        kd=1.0
    )

    state = create_estimated_state(-20.0)

    controller.update(
        target_velocity=-5.0,
        estimated_state=state,
        dt=0.02
    )

    controller.reset()

    assert controller.pid.integral == 0.0

    assert controller.target_velocity is None

    assert controller.desired_acceleration == 0.0

    print("RESET TEST: PASS")


if __name__ == "__main__":

    print("=" * 50)

    print("VERTICAL VELOCITY CONTROLLER VALIDATION")

    print("=" * 50)

    test_reduce_descent_velocity()

    test_increase_descent_velocity()

    test_upward_acceleration()

    test_velocity_reached()

    test_acceleration_saturation()

    test_invalid_timestep()

    test_reset()

    print("\nALL VERTICAL VELOCITY TESTS PASSED")