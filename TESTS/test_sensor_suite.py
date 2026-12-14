from spacecraft.state import SpacecraftState

from sensors.sensor_suite import SensorSuite

from sensors.altimeter import Altimeter
from sensors.velocity_sensor import VelocitySensor
from sensors.accelerometer import Accelerometer
from sensors.gyroscope import Gyroscope


def create_test_state():

    return SpacecraftState(
        x=10.0,
        y=100.0,
        vx=5.0,
        vy=-2.0,
        theta=0.0,
        omega=0.1,
        fuel=200.0,
        time=5.0
    )


def test_sensor_suite_initialization():

    suite = SensorSuite()

    assert suite.altimeter is not None
    assert suite.velocity_sensor is not None
    assert suite.accelerometer is not None
    assert suite.gyroscope is not None

    print("TEST 1: Sensor suite initialization - PASS")


def test_all_sensor_measurements():

    state = create_test_state()

    suite = SensorSuite()

    readings = suite.measure(
        spacecraft_state=state,
        ax=0.0,
        ay=0.0,
        gravity=1.62
    )

    assert readings.altitude.measured_altitude == 100.0

    assert readings.horizontal_velocity.measured_velocity == 5.0

    assert readings.vertical_velocity.measured_velocity == -2.0

    assert readings.acceleration.specific_force_x == 0.0

    assert readings.acceleration.specific_force_y == 1.62

    assert readings.angular_velocity.measured_angular_velocity == 0.1

    print("TEST 2: All sensor measurements - PASS")


def test_ground_elevation():

    state = create_test_state()

    suite = SensorSuite()

    readings = suite.measure(
        spacecraft_state=state,
        ax=0.0,
        ay=0.0,
        gravity=1.62,
        ground_y=40.0
    )

    assert readings.altitude.measured_altitude == 60.0

    print("TEST 3: Ground elevation - PASS")


def test_accelerometer_free_fall():

    state = create_test_state()

    suite = SensorSuite()

    readings = suite.measure(
        spacecraft_state=state,
        ax=0.0,
        ay=-1.62,
        gravity=1.62
    )

    assert abs(
        readings.acceleration.specific_force_x
    ) < 1e-10

    assert abs(
        readings.acceleration.specific_force_y
    ) < 1e-10

    print("TEST 4: Accelerometer free-fall - PASS")


def test_custom_sensors():

    state = create_test_state()

    suite = SensorSuite(
        altimeter=Altimeter(noise_std=0.0),
        velocity_sensor=VelocitySensor(noise_std=0.0),
        accelerometer=Accelerometer(noise_std=0.0),
        gyroscope=Gyroscope(noise_std=0.0)
    )

    readings = suite.measure(
        spacecraft_state=state,
        ax=0.0,
        ay=0.0,
        gravity=1.62
    )

    assert readings.altitude.measured_altitude == 100.0

    print("TEST 5: Custom sensor injection - PASS")


def test_timestamp():

    state = create_test_state()

    suite = SensorSuite()

    readings = suite.measure(
        spacecraft_state=state,
        ax=0.0,
        ay=0.0,
        gravity=1.62
    )

    assert readings.time == 5.0

    print("TEST 6: Timestamp preservation - PASS")


def test_invalid_gravity():

    state = create_test_state()

    suite = SensorSuite()

    try:

        suite.measure(
            spacecraft_state=state,
            ax=0.0,
            ay=0.0,
            gravity=0.0
        )

    except ValueError:

        print("TEST 7: Invalid gravity - PASS")
        return

    raise AssertionError("Invalid gravity was not rejected")


if __name__ == "__main__":

    print("\n================================")
    print("SENSOR SUITE TESTS")
    print("================================\n")

    test_sensor_suite_initialization()
    test_all_sensor_measurements()
    test_ground_elevation()
    test_accelerometer_free_fall()
    test_custom_sensors()
    test_timestamp()
    test_invalid_gravity()

    print("\nALL TESTS COMPLETED")