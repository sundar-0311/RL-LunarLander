import math

from estimation.estimated_state import EstimatedState
from estimation.combined_kalman_estimator import CombinedKalmanEstimator


def test_initialization():

    initial_state = EstimatedState(
        x=10.0,
        y=100.0,
        vx=2.0,
        vy=-5.0,
        theta=0.5,
        omega=0.2,
        time=0.0
    )

    estimator = CombinedKalmanEstimator(initial_state)

    assert estimator.horizontal_filter.x[0, 0] == 10.0
    assert estimator.vertical_filter.x[0, 0] == 100.0
    assert estimator.rotational_filter.x[0, 0] == 0.5

    print("TEST 1: Initialization - PASS")


def test_complete_state_estimation():

    estimator = CombinedKalmanEstimator()

    estimate = estimator.update(
        altitude_reading=100.0,
        horizontal_velocity_reading=2.0,
        vertical_velocity_reading=-1.0,
        gyroscope_reading=0.1,
        horizontal_acceleration=0.0,
        vertical_acceleration=0.0,
        dt=0.02
    )

    assert math.isfinite(estimate.x)
    assert math.isfinite(estimate.y)
    assert math.isfinite(estimate.vx)
    assert math.isfinite(estimate.vy)
    assert math.isfinite(estimate.theta)
    assert math.isfinite(estimate.omega)

    print("TEST 2: Complete state estimation - PASS")

    print("Estimated X:", estimate.x)
    print("Estimated Y:", estimate.y)
    print("Estimated VX:", estimate.vx)
    print("Estimated VY:", estimate.vy)
    print("Estimated Theta:", estimate.theta)
    print("Estimated Omega:", estimate.omega)


def test_time_update():

    estimator = CombinedKalmanEstimator()

    estimator.update(
        altitude_reading=100.0,
        horizontal_velocity_reading=0.0,
        vertical_velocity_reading=0.0,
        gyroscope_reading=0.0,
        horizontal_acceleration=0.0,
        vertical_acceleration=0.0,
        dt=0.02
    )

    assert abs(estimator.time - 0.02) < 1e-10

    print("TEST 3: Time update - PASS")


def test_multiple_updates():

    estimator = CombinedKalmanEstimator()

    for _ in range(100):

        estimate = estimator.update(
            altitude_reading=100.0,
            horizontal_velocity_reading=1.0,
            vertical_velocity_reading=-0.5,
            gyroscope_reading=0.1,
            horizontal_acceleration=0.0,
            vertical_acceleration=0.0,
            dt=0.02
        )

    assert abs(estimate.time - 2.0) < 1e-10

    assert math.isfinite(estimate.x)
    assert math.isfinite(estimate.y)
    assert math.isfinite(estimate.theta)

    print("TEST 4: Multiple updates - PASS")
    print("Final estimated time:", estimate.time)


def test_ground_elevation():

    estimator = CombinedKalmanEstimator()

    estimate = estimator.update(
        altitude_reading=10.0,
        horizontal_velocity_reading=0.0,
        vertical_velocity_reading=0.0,
        gyroscope_reading=0.0,
        horizontal_acceleration=0.0,
        vertical_acceleration=0.0,
        dt=0.02,
        ground_y=40.0
    )

    assert estimate.y > 40.0

    print("TEST 5: Ground elevation - PASS")
    print("Estimated world Y:", estimate.y)


def test_optional_horizontal_position():

    estimator = CombinedKalmanEstimator()

    estimate = estimator.update(
        altitude_reading=100.0,
        horizontal_velocity_reading=0.0,
        vertical_velocity_reading=0.0,
        gyroscope_reading=0.0,
        horizontal_acceleration=0.0,
        vertical_acceleration=0.0,
        dt=0.02,
        horizontal_position_reading=20.0
    )

    assert estimate.x > 0.0

    print("TEST 6: Optional horizontal position - PASS")
    print("Estimated X:", estimate.x)


def test_invalid_dt():

    estimator = CombinedKalmanEstimator()

    try:

        estimator.update(
            altitude_reading=100.0,
            horizontal_velocity_reading=0.0,
            vertical_velocity_reading=0.0,
            gyroscope_reading=0.0,
            horizontal_acceleration=0.0,
            vertical_acceleration=0.0,
            dt=0.0
        )

    except ValueError:

        print("TEST 7: Invalid timestep - PASS")
        return

    raise AssertionError("Invalid timestep was not rejected")


if __name__ == "__main__":

    print("\n===================================")
    print("COMBINED KALMAN ESTIMATOR TESTS")
    print("===================================\n")

    test_initialization()
    test_complete_state_estimation()
    test_time_update()
    test_multiple_updates()
    test_ground_elevation()
    test_optional_horizontal_position()
    test_invalid_dt()

    print("\nALL TESTS COMPLETED")