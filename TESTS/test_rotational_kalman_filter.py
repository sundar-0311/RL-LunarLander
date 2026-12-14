import numpy as np

from estimation.rotational_kalman_filter import RotationalKalmanFilter


def test_initialization():

    kf = RotationalKalmanFilter(
        initial_theta=0.5,
        initial_omega=0.2
    )

    assert kf.x[0, 0] == 0.5
    assert kf.x[1, 0] == 0.2

    print("TEST 1: Initialization - PASS")


def test_angular_prediction():

    kf = RotationalKalmanFilter(
        initial_theta=0.0,
        initial_omega=1.0,
        gyroscope_std=0.01
    )

    estimate = kf.update(
    gyroscope_reading=1.0,
    dt=0.02
)

    assert estimate.theta > 0.0
    assert np.isfinite(estimate.omega)

    print("TEST 2: Angular prediction - PASS")
    print("Estimated theta:", estimate.theta)
    print("Estimated omega:", estimate.omega)


def test_positive_angular_acceleration():

    kf = RotationalKalmanFilter(
        initial_theta=0.0,
        initial_omega=0.0
    )

    estimate = kf.update(
        gyroscope_reading=0.2,
        dt=0.02
    )

    assert estimate.theta > 0.0
    assert estimate.omega > 0.0

    print("TEST 3: Positive angular acceleration - PASS")
    print("Estimated omega:", estimate.omega)


def test_negative_angular_acceleration():

    kf = RotationalKalmanFilter(
        initial_theta=0.0,
        initial_omega=2.0
    )

    estimate = kf.update(
        gyroscope_reading=1.9,
        dt=0.02
    )

    assert estimate.omega < 2.0

    print("TEST 4: Negative angular acceleration - PASS")


def test_gyroscope_correction():

    kf = RotationalKalmanFilter(
        initial_theta=0.0,
        initial_omega=0.0,
        gyroscope_std=0.01
    )

    estimate = kf.update(
        gyroscope_reading=5.0,
        dt=0.02
    )

    assert estimate.omega > 0.0

    print("TEST 5: Gyroscope correction - PASS")
    print("Estimated omega:", estimate.omega)


def test_covariance():

    kf = RotationalKalmanFilter()

    for _ in range(100):

        kf.update(
            gyroscope_reading=0.5,
            dt=0.02
        )

    assert np.all(np.isfinite(kf.P))

    assert np.allclose(
        kf.P,
        kf.P.T,
        atol=1e-10
    )

    assert np.all(
        np.linalg.eigvalsh(kf.P) >= -1e-10
    )

    print("TEST 6: Covariance stability - PASS")


def test_invalid_dt():

    kf = RotationalKalmanFilter()

    try:

        kf.update(
            gyroscope_reading=0.0,
            dt=0.0
        )

    except ValueError:

        print("TEST 7: Invalid time step - PASS")
        return

    raise AssertionError("Invalid timestep was not rejected")


if __name__ == "__main__":

    print("\n===================================")
    print("ROTATIONAL KALMAN FILTER TESTS")
    print("===================================\n")

    test_initialization()
    test_angular_prediction()
    test_positive_angular_acceleration()
    test_negative_angular_acceleration()
    test_gyroscope_correction()
    test_covariance()
    test_invalid_dt()

    print("\nALL TESTS COMPLETED")