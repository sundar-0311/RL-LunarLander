import numpy as np

from estimation.horizontal_kalman_filter import HorizontalKalmanFilter


def test_initialization():

    kf = HorizontalKalmanFilter(
        initial_x=10.0,
        initial_vx=5.0
    )

    assert kf.x[0, 0] == 10.0
    assert kf.x[1, 0] == 5.0

    print("TEST 1: Initialization - PASS")


def test_horizontal_prediction():

    kf = HorizontalKalmanFilter(
        initial_x=0.0,
        initial_vx=5.0
    )

    estimate = kf.update(
        horizontal_velocity_reading=5.0,
        horizontal_acceleration=0.0,
        dt=0.02
    )

    assert estimate.x > 0.0
    assert np.isfinite(estimate.vx)

    print("TEST 2: Horizontal prediction - PASS")
    print("Estimated X:", estimate.x)
    print("Estimated VX:", estimate.vx)


def test_horizontal_acceleration():

    kf = HorizontalKalmanFilter(
        initial_x=0.0,
        initial_vx=0.0,
        position_std=0.1,
        velocity_std=0.1
    )

    estimate = kf.update(
        horizontal_velocity_reading=0.2,
        horizontal_acceleration=10.0,
        dt=0.02
    )

    assert estimate.vx > 0.0
    assert estimate.x > 0.0

    print("TEST 3: Horizontal acceleration - PASS")
    print("Estimated VX:", estimate.vx)


def test_negative_acceleration():

    kf = HorizontalKalmanFilter(
        initial_x=0.0,
        initial_vx=2.0
    )

    estimate = kf.update(
        horizontal_velocity_reading=1.9,
        horizontal_acceleration=-5.0,
        dt=0.02
    )

    assert estimate.vx < 2.0

    print("TEST 4: Negative horizontal acceleration - PASS")


def test_position_measurement():

    kf = HorizontalKalmanFilter(
        initial_x=10.0,
        initial_vx=0.0,
        position_std=0.1,
        velocity_std=0.1
    )

    estimate = kf.update(
        horizontal_velocity_reading=0.0,
        horizontal_acceleration=0.0,
        dt=0.02,
        position_reading=12.0
    )

    assert estimate.x > 10.0

    print("TEST 5: Position measurement correction - PASS")
    print("Estimated X:", estimate.x)


def test_covariance():

    kf = HorizontalKalmanFilter()

    for _ in range(100):

        kf.update(
            horizontal_velocity_reading=1.0,
            horizontal_acceleration=0.0,
            dt=0.02
        )

    assert np.all(np.isfinite(kf.P))
    assert np.allclose(kf.P, kf.P.T, atol=1e-10)
    assert np.all(np.linalg.eigvalsh(kf.P) >= -1e-10)

    print("TEST 6: Covariance stability - PASS")


def test_invalid_dt():

    kf = HorizontalKalmanFilter()

    try:

        kf.update(
            horizontal_velocity_reading=0.0,
            horizontal_acceleration=0.0,
            dt=0.0
        )

    except ValueError:

        print("TEST 7: Invalid time step - PASS")
        return

    raise AssertionError("Invalid timestep was not rejected")


if __name__ == "__main__":

    print("\n===================================")
    print("HORIZONTAL KALMAN FILTER TESTS")
    print("===================================\n")

    test_initialization()
    test_horizontal_prediction()
    test_horizontal_acceleration()
    test_negative_acceleration()
    test_position_measurement()
    test_covariance()
    test_invalid_dt()

    print("\nALL TESTS COMPLETED")