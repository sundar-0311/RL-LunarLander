import math

from spacecraft.configuration import SpacecraftConfig
from estimation.fuel_mass_estimator import FuelMassEstimator


def run_tests():

    config = SpacecraftConfig()

    print("=" * 55)
    print("FUEL AND MASS ESTIMATOR VALIDATION")
    print("=" * 55)

    # TEST 1: Initial estimates
    print("\nTEST 1: INITIAL ESTIMATES")

    estimator = FuelMassEstimator(config)

    assert estimator.estimated_fuel == 200.0
    assert estimator.estimated_mass == 1000.0

    print("Estimated fuel:", estimator.estimated_fuel)
    print("Estimated mass:", estimator.estimated_mass)
    print("RESULT: PASS")

    # TEST 2: Full throttle
    print("\nTEST 2: FULL THROTTLE")

    result = estimator.update(
        throttle=1.0,
        dt=1.0
    )

    assert math.isclose(result["fuel_consumed"], 5.0)
    assert math.isclose(result["estimated_fuel"], 195.0)
    assert math.isclose(result["estimated_mass"], 995.0)

    print("Fuel consumed:", result["fuel_consumed"])
    print("Remaining fuel:", result["estimated_fuel"])
    print("Estimated mass:", result["estimated_mass"])
    print("RESULT: PASS")

    # TEST 3: Partial throttle
    print("\nTEST 3: PARTIAL THROTTLE")

    estimator.reset()

    result = estimator.update(
        throttle=0.5,
        dt=10.0
    )

    assert math.isclose(result["fuel_consumed"], 25.0)
    assert math.isclose(result["estimated_fuel"], 175.0)
    assert math.isclose(result["estimated_mass"], 975.0)

    print("Fuel consumed:", result["fuel_consumed"])
    print("Remaining fuel:", result["estimated_fuel"])
    print("Estimated mass:", result["estimated_mass"])
    print("RESULT: PASS")

    # TEST 4: Fuel depletion
    print("\nTEST 4: FUEL DEPLETION")

    low_fuel_estimator = FuelMassEstimator(
        config,
        initial_fuel=1.0
    )

    result = low_fuel_estimator.update(
        throttle=1.0,
        dt=1.0
    )

    assert result["estimated_fuel"] == 0.0
    assert result["estimated_mass"] == config.dry_mass
    assert math.isclose(result["fuel_consumed"], 1.0)

    print("Remaining fuel:", result["estimated_fuel"])
    print("Estimated mass:", result["estimated_mass"])
    print("RESULT: PASS")

    # TEST 5: Zero throttle
    print("\nTEST 5: ZERO THROTTLE")

    estimator.reset()

    result = estimator.update(
        throttle=0.0,
        dt=5.0
    )

    assert result["fuel_consumed"] == 0.0
    assert result["estimated_fuel"] == 200.0

    print("Fuel consumed:", result["fuel_consumed"])
    print("Remaining fuel:", result["estimated_fuel"])
    print("RESULT: PASS")

    # TEST 6: Invalid throttle
    print("\nTEST 6: INVALID THROTTLE")

    try:
        estimator.update(
            throttle=1.5,
            dt=1.0
        )
        assert False, "Expected ValueError"

    except ValueError:
        print("Invalid throttle correctly rejected.")
        print("RESULT: PASS")

    # TEST 7: Invalid timestep
    print("\nTEST 7: INVALID TIMESTEP")

    try:
        estimator.update(
            throttle=0.5,
            dt=0.0
        )
        assert False, "Expected ValueError"

    except ValueError:
        print("Invalid timestep correctly rejected.")
        print("RESULT: PASS")

    # TEST 8: Reset
    print("\nTEST 8: RESET")

    estimator.update(throttle=1.0, dt=2.0)
    estimator.reset()

    assert estimator.estimated_fuel == 200.0
    assert estimator.estimated_mass == 1000.0
    assert estimator.elapsed_time == 0.0

    print("Estimator reset successfully.")
    print("RESULT: PASS")

    print("\n" + "=" * 55)
    print("FUEL AND MASS ESTIMATOR TESTS COMPLETED")
    print("=" * 55)


if __name__ == "__main__":
    run_tests()