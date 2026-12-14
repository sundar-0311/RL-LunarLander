"""Watch the Gymnasium environment in a window, driven by a simple scripted policy
(or random actions with --random). Close the window or press Ctrl+C to stop."""
import sys

from environment import LunarLanderEnv


def scripted(o):
    clearance, vy = o[1] * 100, o[3] * 5
    throttle = 2 if vy < -(0.8 + 0.5 * max(clearance, 0) ** 0.5) else 0
    c = o[4] * 0.5 + 3.0 * o[5] * 0.5
    return throttle * 3 + (0 if abs(c) < 0.01 else 2 if c > 0 else 1)


env = LunarLanderEnv(render_mode="human", randomize=False,
                     initial=dict(x=0.0, altitude=40.0, vx=0.0, vy=0.0, theta=0.0, omega=0.0))
obs, info = env.reset(seed=0)
done = False
while not done:
    action = env.action_space.sample() if "--random" in sys.argv else scripted(obs)
    obs, reward, terminated, truncated, info = env.step(action)
    done = terminated or truncated
print("Outcome:", info["status"], info["crash_reasons"])
env.close()
