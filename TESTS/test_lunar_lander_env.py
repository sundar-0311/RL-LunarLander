"""Phase 12: Gymnasium environment checks."""
import numpy as np
import gymnasium as gym
from gymnasium.utils.env_checker import check_env

import environment  # registers LunarLanderSim-v0
from environment import ENV_ID, LunarLanderEnv

FIXED = dict(x=0.0, altitude=40.0, vx=0.0, vy=0.0, theta=0.0, omega=0.0)


def scripted(o):
    """Throttle against a speed limit that shrinks near the ground; PD on tilt via RCS."""
    clearance, vy = o[1] * 100, o[3] * 5
    throttle = 2 if vy < -(0.8 + 0.5 * max(clearance, 0) ** 0.5) else 0
    c = o[4] * 0.5 + 3.0 * o[5] * 0.5
    return throttle * 3 + (0 if abs(c) < 0.01 else 2 if c > 0 else 1)


def run(env, policy, seed=0):
    o, i = env.reset(seed=seed)
    total, done = 0.0, False
    while not done:
        o, r, te, tr, i = env.step(policy(o))
        total += r
        done = te or tr
    return total, i, te, tr


# 1. Gymnasium API compliance, both action modes
for mode in ("discrete", "continuous"):
    check_env(LunarLanderEnv(action_mode=mode), skip_render_check=True)
print("PASS: check_env (discrete + continuous)")

# 2. Registered id works and spaces are as documented
env = gym.make(ENV_ID)
assert env.observation_space.shape == (10,) and env.action_space.n == 9
assert gym.make(ENV_ID, action_mode="continuous").action_space.shape == (3,)
print("PASS: registration and spaces")

# 3. Same seed -> same episode
a = run(LunarLanderEnv(), lambda o: 3, seed=7)
b = run(LunarLanderEnv(), lambda o: 3, seed=7)
assert a[0] == b[0] and a[1]["time"] == b[1]["time"] and a[1]["initial"] == b[1]["initial"]
print("PASS: seeded reproducibility")

# 4. Scripted policy lands safely: reward, termination and info agree
env = LunarLanderEnv(randomize=False, initial=FIXED)
total, info, te, tr = run(env, scripted)
assert info["status"] == "SAFE_LANDING" and te and not tr and total > 50, (info, total)
print(f"PASS: scripted safe landing (reward {total:.1f}, fuel {info['fuel_used']:.1f} kg)")

# 5. Falling with the engine off crashes: terminal, large negative reward
total, info, te, tr = run(LunarLanderEnv(randomize=False, initial=FIXED), lambda o: 0)
assert info["status"] == "CRASHED" and te and total < -50, (info, total)
print("PASS: free-fall crash terminates with penalty")

# 6. Tilted touchdown beyond the tip angle ends TIPPED_OVER
env = LunarLanderEnv(randomize=False, initial=dict(FIXED, altitude=3.0, theta=0.6, vy=-0.5))
_, info, te, _ = run(env, lambda o: 0)
assert info["status"] == "TIPPED_OVER" and te
print("PASS: tip-over terminates")

# 7. Time limit truncates (hover-ish policy cannot land in 2 s)
env = LunarLanderEnv(randomize=False, initial=dict(FIXED, altitude=200.0), max_episode_time=2.0)
_, info, te, tr = run(env, lambda o: 0)
assert tr and not te
print("PASS: time-limit truncation")

# 8. Continuous actions are clipped, bad actions rejected
env = LunarLanderEnv(action_mode="continuous", randomize=False, initial=FIXED)
env.reset(seed=0)
env.step(np.array([50.0, -50.0, 9.0], dtype=np.float32))
for bad in (np.array([np.nan, 0, 0]), np.zeros(2)):
    try:
        env.step(bad)
        raise SystemExit("bad action accepted")
    except ValueError:
        pass
try:
    LunarLanderEnv().step(0)
    raise SystemExit("step before reset accepted")
except RuntimeError:
    pass
print("PASS: action validation")

# 9. Terrain steps are honoured: clearance is measured over the ledge
env = LunarLanderEnv(randomize=False, terrain_steps=((1.0, 0.5),),
                     initial=dict(FIXED, x=3.0, altitude=10.0))
o, _ = env.reset(seed=0)
assert abs(o[1] * 100 - (10.0 - 0.5 - 2.85)) < 1e-4, o[1] * 100
print("PASS: terrain-aware clearance")

# 10. rgb_array rendering
env = LunarLanderEnv(render_mode="rgb_array", randomize=False, initial=FIXED)
env.reset(seed=0)
env.step(3)
frame = env.render()
assert frame.shape == (540, 960, 3) and frame.dtype == np.uint8 and frame.std() > 1
env.close()
print("PASS: rgb_array render")

print("ALL LUNAR LANDER ENV TESTS PASSED")
