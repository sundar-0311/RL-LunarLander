"""
Phase 12 — Gymnasium environment check, SB3 smoke training and PID baseline.

    python experiments\30_phase_12_env_and_baseline.py [--pid-episodes N] [--no-smoke]

1. check_env on both action modes.
2. Short PPO (continuous) and DQN (discrete) runs, only to prove SB3 can train on it.
   They are NOT trained agents; real training is Phases 13-14.
3. PID baseline on N seeded random starts (same sampler the env uses), written to
   experiments/phase_12_pid_baseline.csv for the Phase 15 comparison.
"""
import argparse
import csv
import os
import time

import numpy as np
from gymnasium.utils.env_checker import check_env

from environment import LunarLanderEnv
from simulation.evaluation import run_pid_episode, summarize
from simulation.scenarios import sample_initial_condition

parser = argparse.ArgumentParser()
parser.add_argument("--pid-episodes", type=int, default=10)
parser.add_argument("--no-smoke", action="store_true")
args = parser.parse_args()

print("=" * 60)
print("1. ENVIRONMENT CHECK")
for mode in ("discrete", "continuous"):
    check_env(LunarLanderEnv(action_mode=mode), skip_render_check=True)
    print(f"   check_env {mode}: OK")

if not args.no_smoke:
    from stable_baselines3 import DQN, PPO
    print("2. SB3 SMOKE TRAINING (not a trained agent)")
    for name, algo, mode in (("PPO", PPO, "continuous"), ("DQN", DQN, "discrete")):
        env = LunarLanderEnv(action_mode=mode)
        t0 = time.time()
        model = algo("MlpPolicy", env, verbose=0, seed=0)
        model.learn(total_timesteps=4000)
        obs, _ = env.reset(seed=0)
        action, _ = model.predict(obs, deterministic=True)
        env.step(action)
        print(f"   {name} ({mode}): 4000 steps in {time.time() - t0:.1f} s, predict/step OK")

print(f"3. PID BASELINE ON {args.pid_episodes} SEEDED RANDOM STARTS")
rng = np.random.default_rng(0)
rows = []
for i in range(args.pid_episodes):
    initial = sample_initial_condition(rng)
    result = run_pid_episode(initial)
    rows.append({"episode": i, **initial, **{k: v for k, v in result.items() if k != "reasons"},
                 "reasons": ";".join(result["reasons"])})
    print(f"   {i:2d} {result['status']:17s} x_err={result['x_error']:.2f} m "
          f"fuel={result['fuel_used']:.1f} kg t={result['time']:.1f} s {result['reasons']}")

if not rows:
    raise SystemExit("No PID episodes requested.")
path = os.path.join(os.path.dirname(__file__), "phase_12_pid_baseline.csv")
with open(path, "w", newline="") as f:
    writer = csv.DictWriter(f, fieldnames=rows[0].keys())
    writer.writeheader()
    writer.writerows(rows)
summary = summarize(rows)
print("   SUMMARY:", {k: round(v, 3) if isinstance(v, float) else v for k, v in summary.items()})
print(f"   written: {path}")
