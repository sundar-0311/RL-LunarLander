import numpy as np

from estimation.vertical_kalman_filter import VerticalKalmanFilter


def test_initialization():

    kf = VerticalKalmanFilter(
        initial_y=100.0,
        initial_vy=-5.0
    )

    assert kf.x[0, 0] == 100.0
    assert kf.x[1, 0] == -5.0

    print("TEST 1: Initialization - PASS")


def test_prediction_and_correction():

    kf = VerticalKalmanFilter(
        initial_y=100.0,
        initial_vy=-5.0,
        altimeter_std=0.5,
        velocity_std=0.2
    )

    estimate = kf.update(
        altitude_reading=99.9,
        vertical_velocity_reading=-5.1,
        vertical_acceleration=0.0,
        dt=0.02
    )

    assert np.isfinite(estimate.y)
    assert np.isfinite(estimate.vy)

    print("TEST 2: Prediction and correction - PASS")
    print("Estimated altitude:", estimate.y)
    print("Estimated vertical velocity:", estimate.vy)


def test_free_fall():

    kf = VerticalKalmanFilter(
        initial_y=100.0,
        initial_vy=0.0,
        altimeter_std=0.1,
        velocity_std=0.1
    )

    estimate = kf.update(
        altitude_reading=100.0,
        vertical_velocity_reading=-0.0324,
        vertical_acceleration=-1.62,
        dt=0.02
    )

    assert estimate.vy < 0

    print("TEST 3: Lunar free-fall - PASS")
    print("Estimated vertical velocity:", estimate.vy)


def test_ground_elevation():

    kf = VerticalKalmanFilter(
        initial_y=50.0,
        initial_vy=0.0
    )

    estimate = kf.update(
        altitude_reading=10.0,
        vertical_velocity_reading=0.0,
        vertical_acceleration=0.0,
        dt=0.02,
        ground_y=40.0
    )

    assert estimate.y > 40.0

    print("TEST 4: Ground elevation - PASS")
    print("Estimated world altitude:", estimate.y)


def test_covariance():

    kf = VerticalKalmanFilter(
        initial_y=100.0,
        initial_vy=-2.0
    )

    for _ in range(100):

        kf.update(
            altitude_reading=99.0,
            vertical_velocity_reading=-2.0,
            vertical_acceleration=0.0,
            dt=0.02
        )

    assert np.all(np.isfinite(kf.P))

    assert np.allclose(kf.P, kf.P.T, atol=1e-10)

    assert np.all(np.linalg.eigvalsh(kf.P) >= -1e-10)

    print("TEST 5: Covariance stability - PASS")


def test_invalid_dt():

    kf = VerticalKalmanFilter()

    try:
        kf.update(
            altitude_reading=100.0,
            vertical_velocity_reading=0.0,
            vertical_acceleration=0.0,
            dt=0.0
        )

    except ValueError:
        print("TEST 6: Invalid time step - PASS")
        return

    raise AssertionError("Invalid dt was not rejected")


if __name__ == "__main__":

    print("\n================================")
    print("VERTICAL KALMAN FILTER TESTS")
    print("================================\n")

    test_initialization()
    test_prediction_and_correction()
    test_free_fall()
    test_ground_elevation()
    test_covariance()
    test_invalid_dt()

    print("\nALL TESTS COMPLETED")