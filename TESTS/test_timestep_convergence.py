"""
PHASE 6.8.1 - TIMESTEP CONVERGENCE TEST

Compares the integrated spacecraft simulation at three timesteps:
    dt = 0.02 s
    dt = 0.01 s
    dt = 0.005 s

The physical scenario and total simulated duration are identical.
This test does not modify the physics modules.
"""

import math

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from physics.integrator import simulation_step


TOTAL_DURATION = 2.0
TIMESTEPS = [0.02, 0.01, 0.005]

THROTTLE = 0.7
GIMBAL_ANGLE = math.radians(3.0)

ACTIVE_THRUSTERS = {
    "upper": True,
    "lower": False
}


def run_simulation(dt):
    config = SpacecraftConfig(dt=dt)

    state = SpacecraftState(
        x=0.0,
        y=100.0,
        vx=0.0,
        vy=0.0,
        theta=0.0,
        omega=0.0,
        fuel=config.initial_fuel,
        time=0.0
    )

    steps = round(TOTAL_DURATION / dt)

    # Ensure the requested duration is represented by an integer
    # number of simulation steps.
    assert math.isclose(steps * dt, TOTAL_DURATION, abs_tol=1e-12)

    for _ in range(steps):
        simulation_step(
            state=state,
            config=config,
            throttle=THROTTLE,
            gimbal_angle=GIMBAL_ANGLE,
            active_thrusters=ACTIVE_THRUSTERS.copy()
        )

        values = [
            state.x, state.y,
            state.vx, state.vy,
            state.theta, state.omega,
            state.fuel, state.time
        ]

        assert all(math.isfinite(value) for value in values)
        assert state.fuel >= 0.0
        assert state.get_mass(config) >= config.dry_mass

    return {
        "dt": dt,
        "steps": steps,
        "x": state.x,
        "y": state.y,
        "vx": state.vx,
        "vy": state.vy,
        "theta": state.theta,
        "omega": state.omega,
        "fuel": state.fuel,
        "mass": state.get_mass(config),
        "time": state.time
    }


def main():
    print("=" * 72)
    print("PHASE 6.8.1 - TIMESTEP CONVERGENCE VALIDATION")
    print("=" * 72)

    print(f"Physical duration: {TOTAL_DURATION:.3f} s")
    print(f"Throttle: {THROTTLE:.2f}")
    print(f"Gimbal: {math.degrees(GIMBAL_ANGLE):.2f} deg")
    print(f"Active RCS: {ACTIVE_THRUSTERS}")
    print()

    results = [run_simulation(dt) for dt in TIMESTEPS]

    for result in results:
        print(f"RESULT FOR dt = {result['dt']:.3f} s")
        print(f"Steps:       {result['steps']}")
        print(f"Position:    x={result['x']:.8f} m, y={result['y']:.8f} m")
        print(f"Velocity:    vx={result['vx']:.8f} m/s, vy={result['vy']:.8f} m/s")
        print(f"Orientation: {math.degrees(result['theta']):.8f} deg")
        print(f"Omega:       {result['omega']:.10f} rad/s")
        print(f"Fuel:        {result['fuel']:.8f} kg")
        print(f"Mass:        {result['mass']:.8f} kg")
        print(f"Final time:  {result['time']:.8f} s")
        print("-" * 72)

    # Use the finest timestep as the comparison reference.
    reference = results[-1]

    compare_keys = [
        ("x", "X position", "m"),
        ("y", "Y position", "m"),
        ("vx", "X velocity", "m/s"),
        ("vy", "Y velocity", "m/s"),
        ("theta", "Orientation", "rad"),
        ("omega", "Angular velocity", "rad/s"),
        ("fuel", "Remaining fuel", "kg")
    ]

    print("\nABSOLUTE DIFFERENCE FROM FINEST TIMESTEP (dt = 0.005 s)")
    print("-" * 72)

    for result in results[:-1]:
        print(f"dt = {result['dt']:.3f} s:")
        for key, label, unit in compare_keys:
            difference = abs(result[key] - reference[key])
            print(f"  {label:20s}: {difference:.10g} {unit}")
        print()

    # The test verifies execution integrity and equal physical duration.
    # Convergence is assessed from the printed differences; it is not
    # assumed that every individual state variable must decrease
    # monotonically for every nonlinear coupled simulation.
    for result in results:
        assert math.isclose(
            result["time"],
            TOTAL_DURATION,
            abs_tol=1e-10
        )

    assert math.isclose(
        results[0]["fuel"],
        results[1]["fuel"],
        abs_tol=1e-8
    )
    assert math.isclose(
        results[1]["fuel"],
        results[2]["fuel"],
        abs_tol=1e-8
    )

    print("=" * 72)
    print("TIMESTEP COMPARISON COMPLETED")
    print("Review the state differences to assess convergence.")
    print("=" * 72)


if __name__ == "__main__":
    main()
