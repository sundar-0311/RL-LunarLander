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


def run_command(mapper, state, config, acceleration):
    return mapper.update(
        desired_angular_acceleration=acceleration,
        state=state,
        config=config
    )


def test_fractional_demand_cancels_on_reversal():
    state, config = create_state()
    mapper = RCSActuatorMapper()

    clockwise = run_command(mapper, state, config, 0.012)
    assert clockwise["actual_torque"] == 0.0
    assert abs(clockwise["pulse_accumulator"] - 0.5) < 1e-9

    anticlockwise = run_command(mapper, state, config, -0.012)
    assert anticlockwise["actual_torque"] == 0.0
    assert abs(anticlockwise["pulse_accumulator"]) < 1e-9
    assert not any(anticlockwise["active_thrusters"].values())

    print("FRACTIONAL DEMAND CANCELLATION: PASS")


def test_reversal_does_not_fire_stale_direction():
    state, config = create_state()
    mapper = RCSActuatorMapper()

    # Build a positive residual without reaching a firing threshold.
    run_command(mapper, state, config, 0.012)
    assert mapper.pulse_accumulator > 0.0

    # A reversed command must reduce the signed residual, not fire
    # an old clockwise pulse.
    result = run_command(mapper, state, config, -0.006)

    assert result["actual_torque"] == 0.0
    assert not result["active_thrusters"]["upper"]
    assert not result["active_thrusters"]["lower"]
    assert not result["active_thrusters"]["upper_reverse"]
    assert not result["active_thrusters"]["lower_reverse"]
    assert abs(result["pulse_accumulator"] - 0.25) < 1e-9

    print("NO STALE-DIRECTION PULSE: PASS")


def test_sustained_anticlockwise_command_fires_correct_pair():
    state, config = create_state()
    mapper = RCSActuatorMapper()

    first = run_command(mapper, state, config, -0.012)
    second = run_command(mapper, state, config, -0.012)

    assert first["actual_torque"] == 0.0
    assert second["actual_torque"] == -40.0
    assert second["pulse_direction"] == -1
    assert second["active_thrusters"]["upper_reverse"]
    assert second["active_thrusters"]["lower_reverse"]
    assert not second["active_thrusters"]["upper"]
    assert not second["active_thrusters"]["lower"]

    print("REVERSED COMMAND FIRING: PASS")


def test_zero_command_preserves_fractional_residual():
    state, config = create_state()
    mapper = RCSActuatorMapper()

    run_command(mapper, state, config, 0.012)
    before = mapper.pulse_accumulator

    result = run_command(mapper, state, config, 0.0)

    assert result["actual_torque"] == 0.0
    assert abs(mapper.pulse_accumulator - before) < 1e-9
    assert not any(result["active_thrusters"].values())

    print("ZERO COMMAND RESIDUAL PRESERVATION: PASS")


def test_symmetric_reversal_pulse_counts():
    state, config = create_state()
    mapper = RCSActuatorMapper()

    clockwise_pulses = 0
    anticlockwise_pulses = 0

    # 20 half-duty commands should produce 10 pulses in each direction.
    for _ in range(20):
        result = run_command(mapper, state, config, 0.012)
        clockwise_pulses += result["pulse_fired"] and result["pulse_direction"] == 1

    mapper.reset()

    for _ in range(20):
        result = run_command(mapper, state, config, -0.012)
        anticlockwise_pulses += result["pulse_fired"] and result["pulse_direction"] == -1

    assert clockwise_pulses == 10
    assert anticlockwise_pulses == 10
    assert abs(mapper.pulse_accumulator) < 1e-9

    print("SYMMETRIC PULSE COUNTS: PASS")


if __name__ == "__main__":
    print("=" * 60)
    print("RCS DIRECTION-REVERSAL VALIDATION")
    print("=" * 60)

    test_fractional_demand_cancels_on_reversal()
    test_reversal_does_not_fire_stale_direction()
    test_sustained_anticlockwise_command_fires_correct_pair()
    test_zero_command_preserves_fractional_residual()
    test_symmetric_reversal_pulse_counts()

    print("\\nALL DIRECTION-REVERSAL TESTS PASSED")
