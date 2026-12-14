"""
Phase 10 validation: the 13 required landing scenarios, passive physics only
(engine off), so contact, impact, classification and tipping are tested in
isolation from the controller. Each prints initial / expected / actual / PASS.
"""
import math

from physics.integrator import simulation_step
from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

STAND = 2.85  # COM height above ground when the feet rest on it


def drop(clearance=0.3, x=0.0, vx=0.0, vy=-1.0, theta=0.0, omega=0.0,
         terrain=(), seconds=6.0, stop_at_first_contact=False):
    """Free-fall with ground contact. Returns first-contact and final records."""
    config = SpacecraftConfig(terrain_steps=terrain)
    s = SpacecraftState(x=x, y=config.ground_at(x) + STAND + clearance,
                        vx=vx, vy=vy, theta=theta, omega=omega)
    first = None
    result = None
    for _ in range(int(seconds / config.dt)):
        result = simulation_step(s, config, throttle=0.0, enable_ground_contact=True)
        diag = result["ground_contact_diagnostics"]
        if first is None and diag["contact"]["any_contact"]:
            first = {"left": diag["contact"]["left_contact"],
                     "right": diag["contact"]["right_contact"],
                     "classification": result["landing_classification"],
                     "reasons": list((diag["impact"] or {}).get("reasons", [])),
                     "vy_after": s.vy}
            if stop_at_first_contact:
                break
    return {"first": first, "final": result["landing_classification"],
            "state": s, "result": result, "config": config}


results = []


def check(name, initial, expected, actual, ok):
    print(f"\n[{name}]\n  initial : {initial}\n  expected: {expected}\n  actual  : {actual}\n  -> {'PASS' if ok else 'FAIL'}")
    results.append((name, ok))


# 1. Safe vertical landing
r = drop(vy=-1.0)
check("1 safe vertical", "vy=-1.0 m/s, upright", "SAFE_LANDING",
      f"{r['final']}, vy={r['state'].vy:.3f}", r["final"] == "SAFE_LANDING")

# 2. Hard vertical landing
r = drop(vy=-5.0)
check("2 hard vertical", "vy=-5.0 m/s", "CRASHED (vertical impact speed)",
      f"{r['first']['classification']} {r['first']['reasons']}",
      r["first"]["classification"] == "CRASHED"
      and "EXCESSIVE_VERTICAL_IMPACT_SPEED" in r["first"]["reasons"])

# 3. Excessive horizontal velocity
r = drop(vy=-1.0, vx=3.0)
check("3 horizontal velocity", "vx=3.0, vy=-1.0 m/s", "CRASHED (horizontal impact speed)",
      f"{r['first']['classification']} {r['first']['reasons']}",
      r["first"]["classification"] == "CRASHED"
      and "EXCESSIVE_HORIZONTAL_IMPACT_SPEED" in r["first"]["reasons"])

# 4. Excessive angular velocity
r = drop(vy=-1.0, omega=0.5)
check("4 angular velocity", "omega=0.5 rad/s, vy=-1.0 m/s", "CRASHED (angular velocity)",
      f"{r['first']['classification']} {r['first']['reasons']}",
      r["first"]["classification"] == "CRASHED"
      and "EXCESSIVE_ANGULAR_VELOCITY" in r["first"]["reasons"])

# 5. Tilted touchdown (above the 5 deg limit, below the tip angle)
r = drop(vy=-1.0, theta=math.radians(12.0))
check("5 tilted touchdown", "theta=12 deg, vy=-1.0 m/s", "CRASHED (tilt)",
      f"{r['first']['classification']} {r['first']['reasons']}",
      r["first"]["classification"] == "CRASHED" and "EXCESSIVE_TILT" in r["first"]["reasons"])

# 6. Single-leg contact first (small tilt, within limits)
r = drop(vy=-1.0, theta=math.radians(2.0), stop_at_first_contact=True)
check("6 single leg", "theta=+2 deg (right foot low), vy=-1.0", "only right foot touches first",
      f"left={r['first']['left']} right={r['first']['right']}",
      r["first"]["right"] and not r["first"]["left"])

# 7. Two legs simultaneously
r = drop(vy=-1.0, stop_at_first_contact=True)
check("7 two legs", "theta=0, vy=-1.0", "both feet touch on the same step",
      f"left={r['first']['left']} right={r['first']['right']}",
      r["first"]["left"] and r["first"]["right"])

# 8. Uneven terrain: 0.15 m step under the right foot
r = drop(vy=-1.0, terrain=((1.0, 0.15),))
first = drop(vy=-1.0, terrain=((1.0, 0.15),), stop_at_first_contact=True)["first"]
check("8 uneven terrain", "0.15 m step under right foot, vy=-1.0",
      "right foot touches first, lander does not crash or tip",
      f"first: left={first['left']} right={first['right']}; final {r['final']}",
      first["right"] and not first["left"] and r["final"] in ("SAFE_LANDING", "UNSTABLE_CONTACT"))

# 9. Tipping: touchdown tilted past the 30 deg static tip angle
r = drop(vy=-0.5, theta=math.radians(34.0))
check("9 tipping", "theta=34 deg (tip limit 30.1)", "TIPPED_OVER",
      f"{r['final']}", r["final"] == "TIPPED_OVER")

# 10. No contact
r = drop(clearance=20.0, vy=0.0, seconds=1.0)
check("10 no contact", "20 m above ground, 1 s", "no contact, no landing classification",
      f"classification={r['final']}, first contact={r['first']}", r["first"] is None and r["final"] is None)

# 11. Gear collision: normal velocity is removed, not passed through
r = drop(clearance=0.3, vy=-1.5, stop_at_first_contact=True)
# Falling 0.3 m adds speed before impact: v = sqrt(1.5^2 + 2 g h); restitution is 0.1.
impact_speed = math.sqrt(1.5**2 + 2 * 1.62 * 0.3)
bound = 0.1 * impact_speed + 0.01
check("11 gear collision", "vy=-1.5 m/s, 0.3 m above ground (impact ~1.78 m/s)",
      f"0 <= post-impact vy <= {bound:.3f} (restitution 0.1, not passing through)",
      f"vy_after={r['first']['vy_after']:.3f}", 0.0 <= r["first"]["vy_after"] <= bound)

# 12. Ground penetration is corrected and stays corrected
config = SpacecraftConfig()
s = SpacecraftState(x=0.0, y=STAND - 0.3, vx=0.0, vy=0.0)  # feet 0.3 m underground
for _ in range(100):
    simulation_step(s, config, throttle=0.0, enable_ground_contact=True)
foot_depth = STAND - s.y
check("12 ground penetration", "feet start 0.30 m below ground", "pushed back to <= 0.02 m penetration",
      f"penetration={foot_depth:.4f} m", foot_depth <= 0.02 and math.isfinite(s.y))

# 13. Stable landing stays stable at rest
r = drop(clearance=0.0, vy=0.0, seconds=6.0)
st = r["state"]
check("13 stable rest", "resting on both feet for 6 s", "SAFE_LANDING, no drift, speed ~ 0",
      f"{r['final']}, |v|={math.hypot(st.vx, st.vy):.4f}, x={st.x:.4f}, theta={st.theta:.5f}",
      r["final"] == "SAFE_LANDING" and math.hypot(st.vx, st.vy) < 0.05 and abs(st.x) < 0.05)

passed = sum(ok for _, ok in results)
print(f"\n{passed}/{len(results)} scenarios passed")
assert passed == len(results) == 13, [n for n, ok in results if not ok]
print("ALL PHASE 10 LANDING VALIDATION TESTS PASSED")
