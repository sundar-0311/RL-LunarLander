import sys
from pathlib import Path
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from physics.landing_gear import analyze_impact_velocity


print("=" * 55)
print("IMPACT VELOCITY ANALYSIS TEST")
print("=" * 55)


# TEST 1: Downward impact

velocity = np.array([0.0, -3.0])

result = analyze_impact_velocity(velocity)

assert result["normal_velocity"] == -3.0
assert result["impact_speed"] == 3.0
assert result["is_approaching"] is True

print("TEST 1 PASSED: Downward impact")


# TEST 2: Horizontal movement

velocity = np.array([2.5, 0.0])

result = analyze_impact_velocity(velocity)

assert result["tangential_velocity"] == 2.5
assert result["tangential_speed"] == 2.5
assert result["impact_speed"] == 0.0

print("TEST 2 PASSED: Horizontal movement")


# TEST 3: Moving upwards

velocity = np.array([0.0, 2.0])

result = analyze_impact_velocity(velocity)

assert result["is_separating"] is True
assert result["impact_speed"] == 0.0

print("TEST 3 PASSED: Separating from ground")


# TEST 4: Combined impact

velocity = np.array([1.5, -4.0])

result = analyze_impact_velocity(velocity)

assert result["normal_velocity"] == -4.0
assert result["tangential_velocity"] == 1.5
assert result["impact_speed"] == 4.0
assert result["tangential_speed"] == 1.5

print("TEST 4 PASSED: Combined impact velocity")


# TEST 5: Stationary contact

velocity = np.array([0.0, 0.0])

result = analyze_impact_velocity(velocity)

assert result["is_stationary"] is True
assert result["impact_speed"] == 0.0

print("TEST 5 PASSED: Stationary contact")


# TEST 6: Actual landing foot impact

velocity = np.array([-1.425, -2.725])

result = analyze_impact_velocity(velocity)

print("\nACTUAL LANDING FOOT ANALYSIS")
print("Normal velocity:", result["normal_velocity"], "m/s")
print("Tangential velocity:", result["tangential_velocity"], "m/s")
print("Impact speed:", result["impact_speed"], "m/s")
print("Tangential speed:", result["tangential_speed"], "m/s")

assert result["is_approaching"] is True
assert result["impact_speed"] == 2.725

print("TEST 6 PASSED: Actual landing foot analysis")


print("\n" + "=" * 55)
print("ALL IMPACT VELOCITY TESTS PASSED")
print("=" * 55)