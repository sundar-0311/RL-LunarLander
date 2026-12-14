"""Episode runners that score the PID baseline and any policy on the same metrics."""
import math
from simulation.phase_10_10_runner import Phase1010Runner


def run_pid_episode(initial=None, terrain_steps=(), sensor_noise=None, terrain_slopes=()):
    """Run the closed-loop PID lander to its verdict and return metrics."""
    runner = Phase1010Runner(terrain_steps=terrain_steps, initial=initial,
                            sensor_noise=sensor_noise, terrain_slopes=terrain_slopes)
    while True:
        if runner.step()["done"]:
            break
    s = runner.state
    return {
        "status": runner.terminal_status,
        "time": s.time,
        "fuel_used": runner.config.initial_fuel - s.fuel,
        "x_error": abs(s.x - runner.target_x),
        "final_vy": s.vy,
        "tilt_deg": math.degrees(abs(s.theta)),
        "reasons": list(runner.crash_reasons),
    }


def summarize(results):
    n = len(results)
    safe = [r for r in results if r["status"] == "SAFE_LANDING"]
    out = {"episodes": n, "safe": len(safe), "success_rate": len(safe) / n if n else 0.0}
    if safe:
        for key in ("x_error", "fuel_used", "time"):
            out["mean_" + key] = sum(r[key] for r in safe) / len(safe)
    return out
