import math

from control.rcs_actuator_mapper import RCSActuatorMapper
from estimation.estimated_state import EstimatedState
from spacecraft.configuration import SpacecraftConfig


def run_tests():

    config = SpacecraftConfig()

    state = EstimatedState(
        x=0.0,
        y=100.0,
        vx=0.0,
        vy=0.0,
        theta=0.0,
        omega=0.0,
        time=0.0
    )

    mapper = RCSActuatorMapper()

    print("=" * 55)
    print("RCS ESTIMATED MASS VALIDATION")
    print("=" * 55)

    # TEST 1: Estimated mass calculation

    result = mapper.update(
        desired_angular_acceleration=0.01,
        state=state,
        config=config,
        estimated_mass=995.0
    )

    expected_inertia = (
        995.0 * (config.width**2 + config.height**2) / 12
    )

    assert math.isclose(
        result["moment_of_inertia"],
        expected_inertia
    )

    print("ESTIMATED INERTIA: PASS")

    # TEST 2: RCS activation

    mapper.reset()

    result = mapper.update(
        desired_angular_acceleration=0.1,
        state=state,
        config=config,
        estimated_mass=995.0
    )

    assert result["active_thrusters"]["upper"]
    assert result["active_thrusters"]["lower"]

    print("ESTIMATED MASS RCS ACTIVATION: PASS")

    # TEST 3: Invalid estimated mass

    try:

        mapper.update(
            desired_angular_acceleration=0.1,
            state=state,
            config=config,
            estimated_mass=-100.0
        )

        assert False

    except ValueError:

        print("INVALID MASS VALIDATION: PASS")

    # TEST 4: Configured inertia

    config.moment_of_inertia = 2000.0

    mapper.reset()

    result = mapper.update(
        desired_angular_acceleration=0.01,
        state=state,
        config=config,
        estimated_mass=995.0
    )

    assert math.isclose(
        result["moment_of_inertia"],
        2000.0
    )

    print("CONFIGURED INERTIA: PASS")

    print("\nALL ESTIMATED MASS TESTS PASSED")


if __name__ == "__main__":
    run_tests()