"""Sloped terrain: geometry, contact normal, friction, classification relative to the ground, PID on gentle slopes."""
import math

import numpy as np

from environment import LunarLanderEnv
from physics.integrator import simulation_step
from simulation.evaluation import run_pid_episode
from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState


def slope(deg):
    return ((-1000.0, math.tan(math.radians(deg))),)


def drop(deg, aligned, vn=-1.0, clearance=0.3, secs=10.0):
    """Passive lander dropped on a slope of `deg` degrees (rising to the right when > 0)."""
    config = SpacecraftConfig(terrain_slopes=slope(deg))
    nx, ny = config.ground_normal_at(0.0)
    state = SpacecraftState(x=0.0, y=config.ground_at(0.0) + 2.85 + clearance,
                            vx=vn * nx, vy=vn * ny,
                            theta=config.ground_tilt_at(0.0) if aligned else 0.0)
    first = None
    for _ in range(int(secs / config.dt)):
        result = simulation_step(state, config, throttle=0.0, enable_ground_contact=True)
        if first is None and result["landing_classification"]:
            first = (result["landing_classification"],
                     result["ground_contact_diagnostics"]["impact"]["reasons"])
    return first, result["landing_classification"], state, config


# 1. Terrain geometry
cfg = SpacecraftConfig(terrain_slopes=slope(10.0))
t10 = math.tan(math.radians(10.0))
assert abs(cfg.ground_at(0.0)) < 1e-12 and abs(cfg.ground_at(20.0) - 20.0 * t10) < 1e-9
assert abs(cfg.ground_at(-20.0) + 20.0 * t10) < 1e-9
nx, ny = cfg.ground_normal_at(5.0)
assert abs(math.hypot(nx, ny) - 1.0) < 1e-12 and nx < 0 < ny      # normal leans uphill-away
assert abs(cfg.ground_tilt_at(5.0) + math.radians(10.0)) < 1e-12
ramp = SpacecraftConfig(terrain_slopes=((0.0, 0.2), (10.0, 0.0)))   # ramp then plateau
assert abs(ramp.ground_at(10.0) - 2.0) < 1e-12 and abs(ramp.ground_at(30.0) - 2.0) < 1e-12
assert SpacecraftConfig().ground_normal_at(3.0) == (0.0, 1.0)
for bad in (((5.0, 0.1), (1.0, 0.1)), ((0.0, math.tan(math.radians(25.0))),)):
    try:
        SpacecraftConfig(terrain_slopes=bad)
        raise SystemExit("bad slope accepted")
    except ValueError:
        pass
print("PASS: slope geometry, normal, ramp, validation")

# 2. Aligned touchdown on +-5..20 deg slopes: SAFE and stays put (friction holds, no creep)
for deg in (5, 10, 15, 20, -10, -20):
    first, final, st, c = drop(deg, aligned=True)
    assert first[0] == "SAFE_LANDING" and final == "SAFE_LANDING", (deg, first, final)
    assert abs(st.x) < 0.2 and math.hypot(st.vx, st.vy) < 0.01, (deg, st.x, st.vx, st.vy)
    assert abs(math.degrees(st.theta - c.ground_tilt_at(st.x))) < 1.0
print("PASS: aligned landings on +-5..20 deg slopes are SAFE and stay put")

# 3. Landing upright on a 10 deg slope is 10 deg off the ground: CRASHED (tilt), judged against the ground
first, final, st, c = drop(10, aligned=False)
assert first[0] == "CRASHED" and "EXCESSIVE_TILT" in first[1], first
print("PASS: upright touchdown on 10 deg slope is rated by tilt to the ground")

# 4. Impact speed is the normal component: 15 deg slope, 1 m/s along the normal is acceptable,
#    3 m/s along the normal is a crash
assert drop(15, True, vn=-1.0)[0][0] == "SAFE_LANDING"
hard = drop(15, True, vn=-3.0)[0]
assert hard[0] == "CRASHED" and "EXCESSIVE_VERTICAL_IMPACT_SPEED" in hard[1], hard
print("PASS: impact speed measured along the ground normal")

# 5. A slope steeper than friction would hold is excluded (|slope| <= 20 deg keeps tan <= 0.364 < mu 0.6)
assert math.tan(math.radians(20.0)) < 0.6
print("PASS: supported slopes are inside the friction cone")

# 6. Flat-ground results unchanged by the slope code path (zero-slope segment == no slope)
c0 = SpacecraftConfig(terrain_slopes=((-1000.0, 0.0),))
assert c0.ground_at(7.0) == 0.0 and c0.ground_normal_at(7.0) == (0.0, 1.0)
print("PASS: zero slope equals flat ground")

# 7. Environment accounts for the slope in clearance
env = LunarLanderEnv(randomize=False, terrain_slopes=slope(10.0),
                     initial=dict(x=10.0, altitude=20.0, vx=0.0, vy=0.0, theta=0.0, omega=0.0))
obs, _ = env.reset(seed=0)
assert abs(obs[1] * 100 - (20.0 - 2.85)) < 1e-4, obs[1] * 100
print("PASS: env clearance measured above sloped ground")

# 8. PID closed loop on gentle slopes (guidance flies upright, so only slopes within the
#    5 deg touchdown-tilt limit are expected to land)
for deg in (4, -4):
    r = run_pid_episode(dict(x=15, altitude=60, vx=0, vy=-1.5, theta=0, omega=0),
                        terrain_slopes=slope(deg))
    assert r["status"] == "SAFE_LANDING", (deg, r)
    print(f"PASS: PID lands on a {deg} deg slope (x error {r['x_error']:.2f} m)")

print("ALL SLOPE TESTS PASSED")
