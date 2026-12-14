"""Smoke tests for the live Phase 10.10 runner."""

import math

from simulation.phase_10_10_runner import Phase1010Runner


def main():
    runner = Phase1010Runner()

    # Initialization must not advance the simulation.
    assert runner.state.time == 0.0
    assert runner.steps == 0
    assert not runner.done
    print("PASS: Runner initialization is import-safe")

    # One call must advance exactly one configured physics timestep.
    result = runner.step()

    assert isinstance(result, dict)
    assert result["state"] is runner.state
    assert isinstance(result["telemetry"], dict)
    assert abs(runner.state.time - runner.dt) < 1e-9
    assert runner.steps == 1
    print("PASS: One runner step advances one physics timestep")

    telemetry = result["telemetry"]

    required_keys = {
        "throttle",
        "gimbal_angle",
        "rcs_torque",
        "active_thrusters",
        "landing_classification",
        "contact",
        "estimated_x",
        "estimated_y",
        "estimated_vx",
        "estimated_vy",
    }

    missing = required_keys - telemetry.keys()
    assert not missing, f"Missing telemetry keys: {sorted(missing)}"
    print("PASS: Required live visualization telemetry")

    assert 0.0 <= telemetry["throttle"] <= 1.0
    assert abs(telemetry["gimbal_angle"]) <= runner.config.max_gimbal_angle + 1e-9
    assert math.isfinite(runner.state.x)
    assert math.isfinite(runner.state.y)
    print("PASS: First-step state and actuator bounds")

    # If terminal, subsequent calls must not advance physics.
    if runner.done:
        previous_time = runner.state.time
        terminal_result = runner.step()
        assert runner.state.time == previous_time
        assert terminal_result["done"] is True
        print("PASS: Terminal runner remains stopped")
    else:
        print("PASS: Runner remains active after first step")

    print("\nALL PHASE 10.10 RUNNER SMOKE TESTS PASSED")


if __name__ == "__main__":
    main()
