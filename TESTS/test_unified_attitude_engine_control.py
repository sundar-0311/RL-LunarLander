import math

from spacecraft.configuration import SpacecraftConfig
from estimation.estimated_state import EstimatedState
from control.engine_rcs_coordinator import EngineRCSCoordinator


def create_state():
    return EstimatedState(
        x=0.0,
        y=100.0,
        vx=0.0,
        vy=0.0,
        theta=0.0,
        omega=0.0,
        time=0.0
    )


def main():

    config = SpacecraftConfig()

    mass = 1000.0

    state = create_state()

    coordinator = EngineRCSCoordinator()

    print("=" * 65)
    print("UNIFIED ATTITUDE AND ENGINE CONTROL VALIDATION")
    print("=" * 65)

    # TEST 1: ATTITUDE CONTROL WITHOUT ENGINE TORQUE

    print("\nTEST 1: ATTITUDE CORRECTION")

    desired_alpha = 0.01

    result = coordinator.update(
        thrust=0.0,
        gimbal_angle=0.0,
        estimated_state=state,
        estimated_mass=mass,
        config=config,
        desired_angular_acceleration=desired_alpha
    )

    expected_torque = (
        result["moment_of_inertia"] * desired_alpha
    )

    print("Desired angular acceleration:", desired_alpha)
    print("Expected RCS torque:", expected_torque)
    print("Requested RCS torque:", result["requested_rcs_torque"])

    assert math.isclose(
        result["requested_rcs_torque"],
        expected_torque,
        rel_tol=1e-9
    )

    print("RESULT: PASS")

    # TEST 2: ENGINE TORQUE COMPENSATION

    print("\nTEST 2: ENGINE TORQUE COMPENSATION")

    coordinator.reset()

    result = coordinator.update(
        thrust=2000.0,
        gimbal_angle=math.radians(1.0),
        estimated_state=state,
        estimated_mass=mass,
        config=config,
        desired_angular_acceleration=0.0
    )

    print("Engine torque:", result["engine_torque"])
    print("Requested RCS torque:", result["requested_rcs_torque"])

    assert math.isclose(
        result["requested_rcs_torque"],
        -result["engine_torque"],
        rel_tol=1e-9,
        abs_tol=1e-9
    )

    print("RESULT: PASS")

    # TEST 3: SIMULTANEOUS ATTITUDE CONTROL AND ENGINE COMPENSATION

    print("\nTEST 3: COMBINED TORQUE CONTROL")

    coordinator.reset()

    desired_alpha = 0.01

    result = coordinator.update(
        thrust=2000.0,
        gimbal_angle=math.radians(1.0),
        estimated_state=state,
        estimated_mass=mass,
        config=config,
        desired_angular_acceleration=desired_alpha
    )

    expected_total_torque = (
        result["moment_of_inertia"] * desired_alpha
    )

    expected_rcs_torque = (
        expected_total_torque - result["engine_torque"]
    )

    print("Desired total torque:", expected_total_torque)
    print("Engine torque:", result["engine_torque"])
    print("Requested RCS torque:", result["requested_rcs_torque"])

    assert math.isclose(
        result["requested_rcs_torque"],
        expected_rcs_torque,
        rel_tol=1e-9,
        abs_tol=1e-9
    )

    print("RESULT: PASS")

    # TEST 4: BACKWARD COMPATIBILITY

    print("\nTEST 4: BACKWARD COMPATIBILITY")

    coordinator.reset()

    result = coordinator.update(
        thrust=0.0,
        gimbal_angle=0.0,
        estimated_state=state,
        estimated_mass=mass,
        config=config
    )

    assert result["desired_angular_acceleration"] == 0.0

    print("Old coordinator interface still works.")
    print("RESULT: PASS")

    print("\n" + "=" * 65)
    print("ALL UNIFIED CONTROL TESTS COMPLETED")
    print("=" * 65)


if __name__ == "__main__":
    main()