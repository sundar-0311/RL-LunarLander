"""
Phase 10: tipping detection and post-touchdown settle check.

Run:  $env:PYTHONPATH="E:\\project\\space_proj"; python TESTS\\test_tipping_and_settle.py
"""

import math

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from physics.integrator import simulation_step
from physics.landing_gear import (
    calculate_landing_gear,
    calculate_tip_angle,
    detect_ground_contact,
    evaluate_tipping,
)
from simulation.phase_10_10_runner import Phase1010Runner

config = SpacecraftConfig()
results = []


def record(name, initial, expected, actual, ok):
    results.append(ok)
    print(f"\n{name}")
    print(f"  Initial : {initial}")
    print(f"  Expected: {expected}")
    print(f"  Actual  : {actual}")
    print(f"  {'PASS' if ok else 'FAIL'}")


def tilted_state(theta, vy=0.0):
    """Spacecraft tilted by theta with its lowest foot point just in the ground."""
    state = SpacecraftState(x=0.0, y=3.0, theta=theta, vy=vy, fuel=config.initial_fuel)
    contact = detect_ground_contact(calculate_landing_gear(state, config), config)
    penetration = max(contact["left_penetration"], contact["right_penetration"])
    state.y = 3.0 + penetration - 0.005
    return state


# ---------------------------------------------------------------
# 1. Tip angle: atan((1.45 + 0.20) / 2.85) = 30.07 deg
# ---------------------------------------------------------------
tip_deg = math.degrees(calculate_tip_angle(config))
record("T1 static tip angle", "foot x=1.45, width=0.40, height=2.85",
       "30.07 deg", f"{tip_deg:.2f} deg", abs(tip_deg - 30.07) < 0.01)

# ---------------------------------------------------------------
# 2. evaluate_tipping unit cases
# ---------------------------------------------------------------
touch = {"any_contact": True}
air = {"any_contact": False}
for name, theta_deg, contact, expected in [
    ("T2a below tip angle, in contact", 20.0, touch, False),
    ("T2b above tip angle, in contact", 35.0, touch, True),
    ("T2c above tip angle, airborne", 35.0, air, False),
    ("T2d negative tilt above tip angle", -35.0, touch, True),
]:
    s = SpacecraftState(theta=math.radians(theta_deg), fuel=config.initial_fuel)
    tipped = evaluate_tipping(s, config, contact)["tipped"]
    record(name, f"theta={theta_deg} deg, contact={contact['any_contact']}",
           f"tipped={expected}", f"tipped={tipped}", tipped == expected)

# ---------------------------------------------------------------
# 3. Through the full physics step
# ---------------------------------------------------------------
for name, theta_deg, expected in [
    ("T3a step: 35 deg touchdown", 35.0, "TIPPED_OVER"),
    ("T3b step: 20 deg touchdown", 20.0, "CRASHED"),  # tilt > 5 deg but < tip angle
]:
    s = tilted_state(math.radians(theta_deg))
    r = simulation_step(s, config, throttle=0.0, enable_ground_contact=True)
    cls = r["landing_classification"]
    record(name, f"theta={theta_deg} deg, v=0, one foot at ground", expected, cls,
           cls == expected)

# ---------------------------------------------------------------
# 4. Runner: tipped at first contact is flagged at once, then runs on
# ---------------------------------------------------------------
runner = Phase1010Runner()
runner.state = tilted_state(math.radians(35.0))
out = runner.step()
first = out["telemetry"]["landing_classification"]
record("T4a runner: tip flagged at first contact", "theta=35 deg at ground",
       "TIPPED_OVER flagged, sim not yet done",
       f"{first}, done={out['done']}", first == "TIPPED_OVER" and not out["done"])
tilt0 = abs(runner.state.theta)
guard = 0
while not runner.done and guard < 500:
    runner.step()
    guard += 1
record("T4b runner: run-on then ends", f"run_on_time={runner.run_on_time} s",
       "done, TIPPED_OVER, tilt keeps growing, reasons include TIPPED_OVER",
       f"{runner.terminal_status}, tilt {math.degrees(tilt0):.1f}->"
       f"{math.degrees(abs(runner.state.theta)):.1f} deg, {runner.crash_reasons}",
       runner.done and runner.terminal_status == "TIPPED_OVER"
       and abs(runner.state.theta) > tilt0 and "TIPPED_OVER" in runner.crash_reasons)

# ---------------------------------------------------------------
# 5. Runner: full closed-loop landing must hold for the settle time
# ---------------------------------------------------------------
runner = Phase1010Runner()
guard = 0
while not runner.done and guard < 4000:
    runner.step()
    guard += 1

history = runner.telemetry_history
touchdown_t = runner.touchdown_time
final_t = runner.state.time
post = [t for t in history if t["time"] > touchdown_t + 1e-9]
settling_seen = any(t["landing_classification"] == "SETTLING" for t in history)

record("T5a closed-loop landing outcome", "x=20 m, alt=100 m, vy=-2 m/s",
       "SAFE_LANDING", runner.terminal_status,
       runner.terminal_status == "SAFE_LANDING")
record("T5b settle time honoured", f"settle_time={runner.settle_time} s",
       f"final - touchdown >= {runner.settle_time - runner.dt:.2f} s",
       f"{final_t - touchdown_t:.2f} s",
       final_t - touchdown_t >= runner.settle_time - runner.dt - 1e-9)
record("T5c engine off after touchdown", "all steps after first contact",
       "throttle == 0 and SETTLING reported",
       f"max throttle {max((t['throttle'] for t in post), default=0.0):.3f}, "
       f"settling_seen={settling_seen}",
       settling_seen and all(t["throttle"] == 0.0 for t in post))
record("T5d final state at rest", "after settle",
       "|vx|,|vy|<0.1 m/s, |omega|<0.05 rad/s",
       f"vx={runner.state.vx:.3f}, vy={runner.state.vy:.3f}, omega={runner.state.omega:.4f}",
       abs(runner.state.vx) < 0.1 and abs(runner.state.vy) < 0.1
       and abs(runner.state.omega) < 0.05)

# ---------------------------------------------------------------
# 6. Stepped terrain (physics)
# ---------------------------------------------------------------
terrain = SpacecraftConfig(terrain_steps=((1.0, 0.5),))
record("T6a ground_at", "steps ((1.0, 0.5),)",
       "0.0 at x=0, 0.5 at x=1.45",
       f"{terrain.ground_at(0.0)}, {terrain.ground_at(1.45)}",
       terrain.ground_at(0.0) == 0.0 and terrain.ground_at(1.45) == 0.5)

try:
    SpacecraftConfig(terrain_steps=((2.0, 0.1), (1.0, 0.2)))
    rejected = False
except ValueError:
    rejected = True
record("T6b unsorted steps rejected", "((2.0, 0.1), (1.0, 0.2))",
       "ValueError", "ValueError" if rejected else "accepted", rejected)

s6 = SpacecraftState(x=0.0, y=3.0, fuel=config.initial_fuel)   # feet bottom y=0.15
flat = detect_ground_contact(calculate_landing_gear(s6, config), config)
ledge = detect_ground_contact(calculate_landing_gear(s6, terrain), terrain)
record("T6c flat ground, feet 0.15 m up", "y=3.0, flat", "no contact",
       f"any_contact={flat['any_contact']}", not flat["any_contact"])
record("T6d right foot over 0.5 m ledge", "y=3.0, ledge at x>=1.0",
       "right contact, left none, right penetration 0.35 m",
       f"L={ledge['left_contact']} R={ledge['right_contact']} "
       f"pen={ledge['right_penetration']:.3f}",
       ledge["right_contact"] and not ledge["left_contact"]
       and abs(ledge["right_penetration"] - 0.35) < 1e-6)

# ---------------------------------------------------------------
# 7. Runner scenarios shown in the animation
# ---------------------------------------------------------------
def run_scenario(**kwargs):
    r = Phase1010Runner(**kwargs)
    n = 0
    while not r.done and n < 4000:
        r.step()
        n += 1
    return r

for name, kwargs, expected in [
    ("T7a tip scenario", dict(initial=dict(x=0, altitude=3.0, vy=-0.5, theta=0.60)), "TIPPED_OVER"),
    ("T7b tilt scenario (20 deg)", dict(initial=dict(x=0, altitude=3.0, vy=-0.5, theta=0.35)), "CRASHED"),
    ("T7c 0.15 m ledge landing", dict(terrain_steps=((1.0, 0.15),),
        initial=dict(x=4, altitude=10, vy=-1.0)), "SAFE_LANDING"),
    ("T7d 0.60 m ledge landing (rests tilted ~11 deg, does not topple)", dict(terrain_steps=((1.0, 0.60),),
        initial=dict(x=4, altitude=10, vy=-1.0)), "UNSTABLE_CONTACT"),
]:
    r = run_scenario(**kwargs)
    record(name, str(kwargs), expected,
           f"{r.terminal_status}, tilt {math.degrees(r.state.theta):.1f} deg",
           r.terminal_status == expected)

# ---------------------------------------------------------------
print("\n" + "=" * 60)
print(f"{sum(results)}/{len(results)} checks passed")
assert all(results), "Some tipping/settle checks FAILED"
print("ALL TIPPING AND SETTLE TESTS PASSED")
