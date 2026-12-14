from control.pid_controller import PIDController


def test_proportional():

    pid = PIDController(
        kp=2.0,
        ki=0.0,
        kd=0.0
    )

    output = pid.update(
        setpoint=100,
        measurement=80,
        dt=0.02
    )

    assert output == 40.0

    print("PROPORTIONAL TEST: PASS")


def test_integral():

    pid = PIDController(
        kp=0.0,
        ki=1.0,
        kd=0.0
    )

    output = pid.update(
        setpoint=10,
        measurement=0,
        dt=1.0
    )

    assert output == 10.0

    print("INTEGRAL TEST: PASS")


def test_derivative():

    pid = PIDController(
        kp=0.0,
        ki=0.0,
        kd=1.0
    )

    pid.update(100, 80, 1.0)

    output = pid.update(100, 90, 1.0)

    assert output == -10.0

    print("DERIVATIVE TEST: PASS")


def test_output_limits():

    pid = PIDController(
        kp=10.0,
        ki=0.0,
        kd=0.0,
        output_limits=(-100, 100)
    )

    output = pid.update(
        setpoint=100,
        measurement=0,
        dt=0.02
    )

    assert output == 100

    print("OUTPUT LIMIT TEST: PASS")


def test_integral_limits():

    pid = PIDController(
        kp=0.0,
        ki=1.0,
        kd=0.0,
        integral_limits=(-5, 5)
    )

    for _ in range(10):
        pid.update(10, 0, 1.0)

    assert pid.integral == 5.0

    print("INTEGRAL LIMIT TEST: PASS")


def test_reset():

    pid = PIDController(
        kp=1.0,
        ki=1.0,
        kd=1.0
    )

    pid.update(100, 50, 1.0)

    pid.reset()

    assert pid.integral == 0.0
    assert pid.previous_error is None
    assert pid.output == 0.0

    print("RESET TEST: PASS")


if __name__ == "__main__":

    print("=" * 45)
    print("PID CONTROLLER VALIDATION")
    print("=" * 45)

    test_proportional()
    test_integral()
    test_derivative()
    test_output_limits()
    test_integral_limits()
    test_reset()

    print("\nALL PID TESTS PASSED")