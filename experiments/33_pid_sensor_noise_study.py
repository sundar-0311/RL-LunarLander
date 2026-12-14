"""
PID closed loop with noisy accelerometer and gyro, same seeded starts as the baseline.

    python -u experiments\33_pid_sensor_noise_study.py [--episodes 10]

Reports results only. Nothing is tuned to improve them.
"""
import argparse

import numpy as np

from simulation.evaluation import run_pid_episode, summarize
from simulation.scenarios import sample_initial_condition

LEVELS = {
    "mild":  dict(accel_std=0.05, accel_bias=0.02, gyro_std=0.002, gyro_bias=0.0005),
    "heavy": dict(accel_std=0.20, accel_bias=0.10, gyro_std=0.010, gyro_bias=0.0020),
}

parser = argparse.ArgumentParser()
parser.add_argument("--episodes", type=int, default=10)
args = parser.parse_args()

rng = np.random.default_rng(0)
starts = [sample_initial_condition(rng) for _ in range(args.episodes)]
for level, noise in LEVELS.items():
    results = []
    print(f"== {level}: {noise}", flush=True)
    for i, initial in enumerate(starts):
        r = run_pid_episode(initial, sensor_noise=dict(noise, seed=100 + i))
        results.append(r)
        print(f"   {i:2d} {r['status']:17s} x_err={r['x_error']:.2f} m fuel={r['fuel_used']:.1f} kg "
              f"tilt={r['tilt_deg']:.1f} {r['reasons']}", flush=True)
    print("   SUMMARY:", {k: round(float(v), 3) for k, v in summarize(results).items()}, flush=True)
