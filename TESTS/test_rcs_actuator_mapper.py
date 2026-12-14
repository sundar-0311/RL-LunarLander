from types import SimpleNamespace

from spacecraft.configuration import SpacecraftConfig
from control.rcs_actuator_mapper import RCSActuatorMapper


def create_state():

    config = SpacecraftConfig()

    state = SimpleNamespace(
        theta=0.0,
        get_mass=lambda cfg: cfg.dry_mass + cfg.initial_fuel
    )

    return state, config


def test_clockwise_activation():

    state, config = create_state()

    mapper = RCSActuatorMapper()

    result = mapper.update(
        desired_angular_acceleration=0.024,
        state=state,
        config=config
    )

    assert result["actual_torque"] == 40.0

    assert result["active_thrusters"]["upper"]
    assert result["active_thrusters"]["lower"]

    print("CLOCKWISE ACTIVATION: PASS")


def test_anticlockwise_activation():

    state, config = create_state()

    mapper = RCSActuatorMapper()

    result = mapper.update(
        desired_angular_acceleration=-0.024,
        state=state,
        config=config
    )

    assert result["actual_torque"] == -40.0

    assert result["active_thrusters"]["upper_reverse"]
    assert result["active_thrusters"]["lower_reverse"]

    print("ANTICLOCKWISE ACTIVATION: PASS")


def test_partial_duty_cycle():

    state, config = create_state()

    mapper = RCSActuatorMapper()

    # Approximately 50% of maximum torque.
    desired_acceleration = 0.012

    first = mapper.update(
        desired_acceleration,
        state,
        config
    )

    second = mapper.update(
        desired_acceleration,
        state,
        config
    )

    assert first["duty_cycle"] == 0.5
    assert first["actual_torque"] == 0.0

    assert second["actual_torque"] == 40.0

    print("PARTIAL DUTY CYCLE: PASS")


def test_torque_saturation():

    state, config = create_state()

    mapper = RCSActuatorMapper()

    result = mapper.update(
        desired_angular_acceleration=10.0,
        state=state,
        config=config
    )

    assert result["saturated_torque"] == 40.0
    assert result["actual_torque"] == 40.0

    print("TORQUE SATURATION: PASS")


def test_zero_command():

    state, config = create_state()

    mapper = RCSActuatorMapper()

    result = mapper.update(
        desired_angular_acceleration=0.0,
        state=state,
        config=config
    )

    assert result["actual_torque"] == 0.0

    assert not any(
        result["active_thrusters"].values()
    )

    print("ZERO COMMAND: PASS")


def test_reset():

    state, config = create_state()

    mapper = RCSActuatorMapper()

    mapper.update(
        0.012,
        state,
        config
    )

    mapper.reset()

    assert mapper.pulse_accumulator == 0.0

    print("RESET: PASS")


if __name__ == "__main__":

    print("=" * 55)
    print("RCS ACTUATOR MAPPER VALIDATION")
    print("=" * 55)

    test_clockwise_activation()
    test_anticlockwise_activation()
    test_partial_duty_cycle()
    test_torque_saturation()
    test_zero_command()
    test_reset()

    print("\nALL RCS ACTUATOR MAPPER TESTS PASSED")