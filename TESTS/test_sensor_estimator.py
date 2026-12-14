import math

from spacecraft.state import SpacecraftState

from estimation.sensor_estimator import SensorEstimator

from estimation.estimated_state import EstimatedState

from sensors.sensor_suite import SensorSuite


def create_test_state():

    return SpacecraftState(
        x=10.0,
        y=100.0,
        vx=2.0,
        vy=-1.0,
        theta=0.0,
        omega=0.1,
        fuel=200.0,
        time=0.0
    )


def test_initialization():

    integration = SensorEstimator()

    assert integration.sensor_suite is not None
    assert integration.estimator is not None

    print("TEST 1: Sensor estimator initialization - PASS")


def test_complete_pipeline():

    state = create_test_state()

    integration = SensorEstimator(
        sensor_suite=SensorSuite()
    )

    result = integration.update(
        spacecraft_state=state,
        ax=0.0,
        ay=0.0,
        dt=0.02,
        gravity=1.62
    )

    estimate = result.estimated_state

    assert math.isfinite(estimate.x)
    assert math.isfinite(estimate.y)
    assert math.isfinite(estimate.vx)
    assert math.isfinite(estimate.vy)
    assert math.isfinite(estimate.theta)
    assert math.isfinite(estimate.omega)

    print("TEST 2: Complete sensor-to-estimator pipeline - PASS")

    print("Estimated X:", estimate.x)
    print("Estimated Y:", estimate.y)
    print("Estimated VX:", estimate.vx)
    print("Estimated VY:", estimate.vy)
    print("Estimated Theta:", estimate.theta)
    print("Estimated Omega:", estimate.omega)


def test_accelerometer_conversion():

    integration = SensorEstimator()

    fx, fy = integration.body_to_world(
        specific_force_x=1.0,
        specific_force_y=0.0,
        theta=0.0
    )

    assert abs(fx - 1.0) < 1e-10
    assert abs(fy) < 1e-10

    print("TEST 3: Body-to-world conversion - PASS")


def test_rotated_accelerometer_conversion():

    integration = SensorEstimator()

    fx, fy = integration.body_to_world(
        specific_force_x=1.0,
        specific_force_y=0.0,
        theta=math.pi / 2
    )

    assert abs(fx) < 1e-10
    assert abs(fy - 1.0) < 1e-10

    print("TEST 4: Rotated accelerometer conversion - PASS")


def test_free_fall():

    state = create_test_state()

    integration = SensorEstimator()

    result = integration.update(
        spacecraft_state=state,
        ax=0.0,
        ay=-1.62,
        dt=0.02,
        gravity=1.62
    )

    acceleration = result.sensor_readings.acceleration

    assert abs(acceleration.specific_force_x) < 1e-10
    assert abs(acceleration.specific_force_y) < 1e-10

    print("TEST 5: Free-fall sensor integration - PASS")


def test_estimated_time():

    state = create_test_state()

    integration = SensorEstimator()

    result = integration.update(
        spacecraft_state=state,
        ax=0.0,
        ay=0.0,
        dt=0.02,
        gravity=1.62
    )

    assert abs(result.estimated_state.time - 0.02) < 1e-10

    print("TEST 6: Estimated time update - PASS")


def test_custom_initial_estimate():

    initial = EstimatedState(
        x=10.0,
        y=100.0,
        vx=2.0,
        vy=-1.0,
        theta=0.5,
        omega=0.1,
        time=0.0
    )

    integration = SensorEstimator(
        initial_state=initial
    )

    assert integration.estimated_state.theta == 0.5

    print("TEST 7: Custom initial estimate - PASS")


def test_invalid_dt():

    integration = SensorEstimator()

    try:

        integration.update(
            spacecraft_state=create_test_state(),
            ax=0.0,
            ay=0.0,
            dt=0.0,
            gravity=1.62
        )

    except ValueError:

        print("TEST 8: Invalid timestep - PASS")
        return

    raise AssertionError("Invalid timestep was not rejected")


if __name__ == "__main__":

    print("\n===================================")
    print("SENSOR-ESTIMATOR INTEGRATION TESTS")
    print("===================================\n")

    test_initialization()
    test_complete_pipeline()
    test_accelerometer_conversion()
    test_rotated_accelerometer_conversion()
    test_free_fall()
    test_estimated_time()
    test_custom_initial_estimate()
    test_invalid_dt()

    print("\nALL TESTS COMPLETED")