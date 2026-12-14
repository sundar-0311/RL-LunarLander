"""
Robustness checks added after the 20-start PID study:
  - the 3 starts that failed (seeds 2, 5, 19) now land safely
  - a lander at rest with one foot a few mm up is SAFE_LANDING, not UNSTABLE
  - dynamic rollover: a touchdown below the static tip angle but with spin still tips
  - the live app can start a fresh run
"""
import math
import os

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

import numpy as np

from physics.integrator import simulation_step
from physics.landing_gear import calculate_landing_gear, evaluate_landing_stability
from simulation.evaluation import run_pid_episode
from simulation.phase_10_10_runner import Phase1010Runner
from simulation.scenarios import sample_initial_condition
from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

# 1. Resting with one foot slightly above ground (inside the 1 cm penetration slop)
config = SpacecraftConfig()
theta = -0.0037
state = SpacecraftState(x=0.0, y=2.85, theta=theta)
geometry = calculate_landing_gear(state, config)
deepest = max(config.ground_at(p[0]) - p[1] for key in ("left_foot_endpoints", "right_foot_endpoints")
              for p in geometry[key])
state.y += deepest - 0.009          # deepest foot sinks 9 mm, the other ends up ~3 mm in the air
geometry = calculate_landing_gear(state, config)
assert evaluate_landing_stability(state, geometry, config)["status"] == "SAFE_LANDING"
state.y += 0.10                     # 10 cm up on one side is not a rest pose
geometry = calculate_landing_gear(state, config)
assert evaluate_landing_stability(state, geometry, config)["status"] == "AIRBORNE"
print("PASS: resting with one foot a few mm up is SAFE_LANDING")

# 2. The 3 formerly failing random starts
rng = np.random.default_rng(0)
starts = [sample_initial_condition(rng) for _ in range(20)]
for ep in (2, 5, 19):
    result = run_pid_episode(starts[ep])
    assert result["status"] == "SAFE_LANDING", (ep, result)
    assert result["fuel_used"] < 195.0, (ep, result)
    print(f"PASS: random start {ep} lands safely (fuel {result['fuel_used']:.1f} kg)")

# 2b. Mild sensor noise does not break the landing
noisy = run_pid_episode(starts[0], sensor_noise=dict(accel_std=0.05, accel_bias=0.02,
                                                     gyro_std=0.002, gyro_bias=0.0005, seed=100))
assert noisy["status"] == "SAFE_LANDING" and noisy["x_error"] < 1.0, noisy
print(f"PASS: mild sensor noise landing (x error {noisy['x_error']:.2f} m)")

# 3. Dynamic rollover: 25.8 deg is below the 30.07 deg static tip angle, but 0.6 rad/s carries it over
cfg = SpacecraftConfig()
s = SpacecraftState(x=0.0, y=2.9, vy=-0.5, theta=0.45, omega=0.6)
seen = set()
for _ in range(int(10.0 / cfg.dt)):
    seen.add(simulation_step(s, cfg, throttle=0.0, enable_ground_contact=True)["landing_classification"])
assert "TIPPED_OVER" in seen and abs(math.degrees(s.theta)) > 80, (seen, math.degrees(s.theta))
print("PASS: dynamic rollover ends TIPPED_OVER lying down")

# 4. Live app can start a fresh run (N key path)
from visualization.pygame_app import PygameLanderApp
app = PygameLanderApp(runner=Phase1010Runner(), runner_factory=Phase1010Runner, width=900, height=600)
for _ in range(50):
    app.advance_one_step()
assert app.runner.state.time > 0.5 and app.physics_steps == 50
old_runner = app.runner
app.restart()
assert app.runner is not old_runner and app.runner.state.time == 0.0
assert app.physics_steps == 0 and not app.simulation_finished
app.close()
print("PASS: app restart")

print("ALL PID ROBUSTNESS TESTS PASSED")
