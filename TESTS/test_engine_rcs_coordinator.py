import math

from spacecraft.configuration import SpacecraftConfig
from estimation.estimated_state import EstimatedState

from control.engine_rcs_coordinator import EngineRCSCoordinator


def create_state(theta=0.0):

    return EstimatedState(
        x=0.0,
        y=100.0,
        vx=0.0,
        vy=0.0,
        theta=theta,
        omega=0.0,
        time=0.0
    )


def run_tests():

    config = SpacecraftConfig()

    state = create_state()

    coordinator = EngineRCSCoordinator()

    print("=" * 60)
    print("ENGINE / RCS COORDINATOR VALIDATION")
    print("=" * 60)

    # =====================================
    # TEST 1: ZERO GIMBAL
    # =====================================

    print("\nTEST 1: ZERO GIMBAL ANGLE")

    result = coordinator.update(
        thrust=2000.0,
        gimbal_angle=0.0,
        estimated_state=state,
        estimated_mass=1000.0,
        config=config
    )

    assert math.isclose(result["engine_torque"], 0.0)
    assert math.isclose(result["actual_rcs_torque"], 0.0)
    assert math.isclose(result["net_torque"], 0.0)

    print("Engine torque:", result["engine_torque"])
    print("Net torque:", result["net_torque"])
    print("RESULT: PASS")

    # =====================================
    # TEST 2: POSITIVE GIMBAL
    # =====================================

    print("\nTEST 2: POSITIVE GIMBAL")

    coordinator.reset()

    gimbal = math.radians(5.0)

    result = coordinator.update(
        thrust=2000.0,
        gimbal_angle=gimbal,
        estimated_state=state,
        estimated_mass=1000.0,
        config=config
    )

    expected_engine_torque = (
        -2.0 * 2000.0 * math.sin(gimbal)
    )

    assert math.isclose(
        result["engine_torque"],
        expected_engine_torque,
        abs_tol=1e-9
    )

    assert result["actual_rcs_torque"] > 0

    assert result["rcs_saturated"]

    print("Engine torque:", result["engine_torque"])
    print("Requested RCS torque:", result["requested_rcs_torque"])
    print("Actual RCS torque:", result["actual_rcs_torque"])
    print("Net torque:", result["net_torque"])
    print("RCS saturated:", result["rcs_saturated"])
    print("RESULT: PASS")

    # =====================================
    # TEST 3: NEGATIVE GIMBAL
    # =====================================

    print("\nTEST 3: NEGATIVE GIMBAL")

    coordinator.reset()

    gimbal = math.radians(-5.0)

    result = coordinator.update(
        thrust=2000.0,
        gimbal_angle=gimbal,
        estimated_state=state,
        estimated_mass=1000.0,
        config=config
    )

    assert result["engine_torque"] > 0
    assert result["requested_rcs_torque"] < 0
    assert result["actual_rcs_torque"] < 0

    assert result["rcs_saturated"]

    print("Engine torque:", result["engine_torque"])
    print("Actual RCS torque:", result["actual_rcs_torque"])
    print("Net torque:", result["net_torque"])
    print("RESULT: PASS")

    # =====================================
    # TEST 4: PARTIAL RCS COMPENSATION
    # =====================================

    print("\nTEST 4: PARTIAL RCS COMPENSATION")

    coordinator.reset()

    gimbal = math.radians(0.5)

    result = coordinator.update(
        thrust=2000.0,
        gimbal_angle=gimbal,
        estimated_state=state,
        estimated_mass=1000.0,
        config=config
    )

    assert not result["rcs_saturated"]

    assert result["rcs_duty_cycle"] > 0
    assert result["rcs_duty_cycle"] < 1

    print("Requested RCS torque:",
          result["requested_rcs_torque"])

    print("RCS duty cycle:",
          result["rcs_duty_cycle"])

    print("Actual RCS torque:",
          result["actual_rcs_torque"])

    print("Net torque:",
          result["net_torque"])

    print("RESULT: PASS")

    # =====================================
    # TEST 5: INVALID MASS
    # =====================================

    print("\nTEST 5: INVALID MASS")

    try:

        coordinator.update(
            thrust=1000.0,
            gimbal_angle=0.0,
            estimated_state=state,
            estimated_mass=0.0,
            config=config
        )

        assert False

    except ValueError:

        print("Invalid mass rejected.")
        print("RESULT: PASS")

    # =====================================
    # TEST 6: GIMBAL LIMIT
    # =====================================

    print("\nTEST 6: GIMBAL LIMIT")

    try:

        coordinator.update(
            thrust=1000.0,
            gimbal_angle=config.max_gimbal_angle + 0.1,
            estimated_state=state,
            estimated_mass=1000.0,
            config=config
        )

        assert False

    except ValueError:

        print("Excessive gimbal angle rejected.")
        print("RESULT: PASS")

    print("\n" + "=" * 60)
    print("ENGINE / RCS COORDINATOR TESTS COMPLETED")
    print("=" * 60)


if __name__ == "__main__":
    run_tests()