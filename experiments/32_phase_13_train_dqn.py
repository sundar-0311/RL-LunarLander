"""
Phase 13 — train a DQN lander on LunarLanderSim-v0 (discrete actions).

    python -u experiments\32_phase_13_train_dqn.py [--steps 300000] [--eval-every 50000]

Every --eval-every steps the policy is scored (greedy) on the SAME 20 seeded
starts the PID baseline used (seed 0), so the numbers are directly comparable.
The best-scoring checkpoint is kept at models/dqn_lander.zip and the final
evaluation is written to experiments/phase_13_dqn_eval.csv.
"""
import argparse
import csv
import os

import numpy as np
from stable_baselines3 import DQN

from environment import LunarLanderEnv
from simulation.evaluation import summarize
from simulation.scenarios import sample_initial_condition

parser = argparse.ArgumentParser()
parser.add_argument("--steps", type=int, default=300_000)
parser.add_argument("--eval-every", type=int, default=50_000)
parser.add_argument("--episodes", type=int, default=20)
parser.add_argument("--seed", type=int, default=0)
args = parser.parse_args()

here = os.path.dirname(__file__)
model_path = os.path.join(here, "..", "models", "dqn_lander.zip")


def evaluate(model, n):
    """Greedy rollouts on the PID baseline's seeded starts."""
    rng = np.random.default_rng(0)
    env = LunarLanderEnv(randomize=False)
    rows = []
    for i in range(n):
        initial = sample_initial_condition(rng)
        obs, _ = env.reset(seed=i, options={"initial": initial})
        done = False
        while not done:
            action, _ = model.predict(obs, deterministic=True)
            obs, _, term, trunc, info = env.step(int(action))
            done = term or trunc
        rows.append({"episode": i, **initial, "status": info["status"], "time": info["time"],
                     "fuel_used": info["fuel_used"], "x_error": info["x_error"], "final_vy": info["vy"],
                     "tilt_deg": info["tilt_deg"], "reasons": ";".join(info["crash_reasons"])})
    return rows


env = LunarLanderEnv(action_mode="discrete")
model = DQN("MlpPolicy", env, learning_rate=5e-4, buffer_size=200_000, learning_starts=5_000,
            batch_size=128, gamma=0.995, train_freq=4, target_update_interval=1_000,
            exploration_fraction=0.4, exploration_final_eps=0.05,
            policy_kwargs=dict(net_arch=[128, 128]), seed=args.seed, verbose=0)

best, done_steps = -1.0, 0
while done_steps < args.steps:
    chunk = min(args.eval_every, args.steps - done_steps)
    model.learn(total_timesteps=chunk, reset_num_timesteps=False)
    done_steps += chunk
    rows = evaluate(model, args.episodes)
    summary = summarize(rows)
    statuses = {}
    for r in rows:
        statuses[r["status"]] = statuses.get(r["status"], 0) + 1
    print(f"{done_steps:>8d} steps  safe {summary['safe']}/{summary['episodes']}  {statuses}", flush=True)
    if summary["success_rate"] >= best:
        best = summary["success_rate"]
        model.save(model_path)
        best_rows = rows
        print(f"         saved best ({best:.0%})", flush=True)

with open(os.path.join(here, "phase_13_dqn_eval.csv"), "w", newline="") as f:
    writer = csv.DictWriter(f, fieldnames=best_rows[0].keys())
    writer.writeheader()
    writer.writerows(best_rows)
print("BEST:", {k: round(float(v), 3) for k, v in summarize(best_rows).items()}, flush=True)
