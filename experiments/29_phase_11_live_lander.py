"""
Phase 11 live lander.

    python experiments\29_phase_11_live_lander.py [flat|ledge|boulder|tilt|tip|slope|steep|random [seed]|noisy]

flat    closed-loop landing on flat ground (default, 100 m descent)
ledge   0.15 m ledge under the right foot  -> SAFE_LANDING
boulder 0.60 m ledge under the right foot  -> rests tilted ~11 deg across the ledge (UNSTABLE_CONTACT)
tilt    touchdown at 20 deg tilt           -> CRASHED (excessive tilt)
tip     touchdown at 34 deg tilt           -> TIPPED_OVER (watch it topple)
slope   PID landing on a 4 deg slope (feet land flat on the slope -> SAFE_LANDING)
steep   lander lands aligned on a 15 deg slope, passive (physics demo, SAFE_LANDING)
random  PID from a seeded random start; press N for the next seed
noisy   default landing with noisy accelerometer and gyro

Press N in the window to start a fresh run.
"""
import math
import sys

import numpy as np

from simulation.scenarios import sample_initial_condition
from simulation.phase_10_10_runner import Phase1010Runner
from visualization.pygame_app import PygameLanderApp

SCENARIOS = {
    "flat": {},
    "ledge": dict(terrain_steps=((1.0, 0.15),),
                  initial=dict(x=4, altitude=10, vy=-1.0)),
    "boulder": dict(terrain_steps=((1.0, 0.60),),
                    initial=dict(x=4, altitude=10, vy=-1.0)),
    "tilt": dict(initial=dict(x=0, altitude=3.0, vy=-0.5, theta=0.35)),
    "tip": dict(initial=dict(x=0, altitude=3.0, vy=-0.5, theta=0.60)),
    "slope": dict(terrain_slopes=((-1000.0, math.tan(math.radians(4.0))),),
                  initial=dict(x=15, altitude=60, vy=-1.5)),
    # Starts aligned with the surface just above it: shows the slope physics, not PID flight.
    "steep": dict(terrain_slopes=((-1000.0, math.tan(math.radians(15.0))),),
                  initial=dict(x=0, altitude=3.3, vy=-0.4, theta=-math.radians(15.0))),
}


NOISE = dict(accel_std=0.05, accel_bias=0.02, gyro_std=0.002, gyro_bias=0.0005, seed=1)


def make_factory(scenario, seed):
    if scenario == "random":
        counter = iter(range(seed, seed + 10**6))

        def factory():
            rng = np.random.default_rng(next(counter))
            return Phase1010Runner(initial=sample_initial_condition(rng))
        return factory
    if scenario == "noisy":
        return lambda: Phase1010Runner(sensor_noise=NOISE)
    return lambda: Phase1010Runner(**SCENARIOS[scenario])


def main(scenario="flat", seed=0):
    factory = make_factory(scenario, seed)
    runner = factory()

    app = PygameLanderApp(
        runner=runner,
        runner_factory=factory,
        width=1280,
        height=720,
        fps=60
    )

    app.run()


if __name__ == "__main__":
    name = sys.argv[1] if len(sys.argv) > 1 else "flat"
    if name not in (*SCENARIOS, "random", "noisy"):
        sys.exit(f"Unknown scenario '{name}'. Choose from: {', '.join((*SCENARIOS, 'random', 'noisy'))}")
    main(name, int(sys.argv[2]) if len(sys.argv) > 2 else 0)
