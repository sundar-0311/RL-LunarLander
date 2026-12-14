import math

from spacecraft.state import SpacecraftState

from estimation.estimated_state import EstimatedState

from estimation.telemetry import TelemetryLogger

from estimation.sensor_estimator import SensorEstimator


def create_actual_state():

    return SpacecraftState(
        x=10.0,
        y=100.0,
        vx=2.0,
        vy=-1.0,
        theta=0.1,
        omega=0.2,
        fuel=200.0,
        time=0.02
    )


def create_estimated_state():

    return EstimatedState(
        x=9.8,
        y=99.9,
        vx=1.9,
        vy=-0.9,
        theta=0.08,
        omega=0.18,
        time=0.02
    )


def test_telemetry_initialization():

    logger = TelemetryLogger()

    assert len(logger) == 0
    assert logger.get_records() == []

    print("TEST 1: Telemetry initialization - PASS")


def test_record_creation():

    actual = create_actual_state()

    integration = SensorEstimator()

    result = integration.update(
        spacecraft_state=actual,
        ax=0.0,
        ay=0.0,
        dt=0.02,
        gravity=1.62
    )

    logger = TelemetryLogger()

    record = logger.log(
        actual_state=actual,
        sensor_readings=result.sensor_readings,
        estimated_state=result.estimated_state
    )

    assert record.actual_state["y"] == 100.0

    assert record.measured_state["altitude"] == 100.0

    assert math.isfinite(record.estimated_state["y"])

    print("TEST 2: Record creation - PASS")


def test_actual_and_estimated_separation():

    actual = create_actual_state()

    estimated = create_estimated_state()

    integration = SensorEstimator()

    result = integration.update(
        spacecraft_state=actual,
        ax=0.0,
        ay=0.0,
        dt=0.02,
        gravity=1.62
    )

    logger = TelemetryLogger()

    record = logger.log(
        actual_state=actual,
        sensor_readings=result.sensor_readings,
        estimated_state=estimated
    )

    assert record.actual_state["x"] == 10.0

    assert record.estimated_state["x"] == 9.8

    assert record.actual_state is not record.estimated_state

    print("TEST 3: Actual and estimated separation - PASS")


def test_estimation_errors():

    actual = create_actual_state()

    estimated = create_estimated_state()

    integration = SensorEstimator()

    result = integration.update(
        spacecraft_state=actual,
        ax=0.0,
        ay=0.0,
        dt=0.02,
        gravity=1.62
    )

    logger = TelemetryLogger()

    record = logger.log(
        actual_state=actual,
        sensor_readings=result.sensor_readings,
        estimated_state=estimated
    )

    assert abs(record.estimation_errors["x"] - 0.2) < 1e-10

    assert abs(record.estimation_errors["y"] - 0.1) < 1e-10

    assert abs(record.estimation_errors["vx"] - 0.1) < 1e-10

    print("TEST 4: Estimation error calculation - PASS")


def test_multiple_records():

    actual = create_actual_state()

    integration = SensorEstimator()

    logger = TelemetryLogger()

    for _ in range(5):

        result = integration.update(
            spacecraft_state=actual,
            ax=0.0,
            ay=0.0,
            dt=0.02,
            gravity=1.62
        )

        actual.time = result.estimated_state.time

        logger.log(
            actual_state=actual,
            sensor_readings=result.sensor_readings,
            estimated_state=result.estimated_state
        )

    assert len(logger) == 5

    print("TEST 5: Multiple telemetry records - PASS")


def test_rmse():

    actual = create_actual_state()

    integration = SensorEstimator()

    logger = TelemetryLogger()

    for _ in range(4):

        result = integration.update(
            spacecraft_state=actual,
            ax=0.0,
            ay=0.0,
            dt=0.02,
            gravity=1.62
        )

        actual.time = result.estimated_state.time

        # Create a controlled estimated state for testing RMSE.
        estimated = EstimatedState(
            x=actual.x - 0.2,
            y=actual.y - 0.1,
            vx=actual.vx - 0.1,
            vy=actual.vy - 0.2,
            theta=actual.theta - 0.01,
            omega=actual.omega - 0.02,
            time=actual.time
        )

        logger.log(
            actual_state=actual,
            sensor_readings=result.sensor_readings,
            estimated_state=estimated
        )

    rmse = logger.calculate_rmse("y")

    assert abs(rmse - 0.1) < 1e-10

    print("TEST 6: RMSE calculation - PASS")
    print("Altitude RMSE:", rmse)


def test_invalid_variable():

    logger = TelemetryLogger()

    try:

        logger.calculate_rmse("invalid")

    except ValueError:

        print("TEST 7: Invalid RMSE variable - PASS")
        return

    raise AssertionError("Invalid variable was not rejected")


def test_clear():

    logger = TelemetryLogger()

    logger.clear()

    assert len(logger) == 0

    print("TEST 8: Clear telemetry - PASS")


if __name__ == "__main__":

    print("\n================================")
    print("TELEMETRY SYSTEM TESTS")
    print("================================\n")

    test_telemetry_initialization()
    test_record_creation()
    test_actual_and_estimated_separation()
    test_estimation_errors()
    test_multiple_records()
    test_rmse()
    test_invalid_variable()
    test_clear()

    print("\nALL TESTS COMPLETED")