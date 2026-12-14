import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
import math

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.landing_gear import calculate_landing_gear


config = SpacecraftConfig()

state = SpacecraftState(
    x=0.0,
    y=100.0,
    vx=0.0,
    vy=0.0,
    theta=0.0,
    omega=0.0,
    fuel=config.initial_fuel,
    time=0.0
)

geometry = calculate_landing_gear(state, config)

print("=" * 50)
print("LANDING GEAR GEOMETRY TEST")
print("=" * 50)

for name, coordinates in geometry.items():
    print(f"{name}: {coordinates}")

# Verify foot centres
assert math.isclose(
    geometry["left_foot_center"][0], -1.45,
    abs_tol=1e-9
)

assert math.isclose(
    geometry["left_foot_center"][1], 97.15,
    abs_tol=1e-9
)

assert math.isclose(
    geometry["right_foot_center"][0], 1.45,
    abs_tol=1e-9
)

assert math.isclose(
    geometry["right_foot_center"][1], 97.15,
    abs_tol=1e-9
)

print("\nALL LANDING GEAR GEOMETRY TESTS PASSED")