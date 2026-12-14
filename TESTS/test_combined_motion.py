import math
from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from physics.integrator import simulation_step


# ==========================================
# CONFIGURATION
# ==========================================

config = SpacecraftConfig()

state = SpacecraftState(
    x=0,
    y=100,
    vx=0,
    vy=0,
    theta=0,
    omega=0,
    fuel=200
)

TOTAL_STEPS = 500

print("=" * 60)
print("COMBINED TRANSLATION AND ROTATION TEST")
print("=" * 60)


# ==========================================
# RUN SIMULATION
# ==========================================

for step in range(TOTAL_STEPS):

    result = simulation_step(
        state,
        config,
        throttle=1.0,
        gimbal_angle=math.radians(5)
    )

    # Validate numerical stability
    values = [
        state.x,
        state.y,
        state.vx,
        state.vy,
        state.theta,
        state.omega,
        state.fuel
    ]

    assert all(math.isfinite(value) for value in values)

    # Validate fuel and mass
    assert state.fuel >= 0
    assert state.get_mass(config) >= config.dry_mass

    # Print progress every 100 steps
    if (step + 1) % 100 == 0:

        print(f"\nSTEP {step + 1}")
        print("Time:", state.time)
        print("X position:", state.x)
        print("Y position:", state.y)
        print("Horizontal velocity:", state.vx)
        print("Vertical velocity:", state.vy)
        print("Orientation:", math.degrees(state.theta))
        print("Angular velocity:", state.omega)
        print("Fuel:", state.fuel)


# ==========================================
# FINAL RESULTS
# ==========================================

print("\n" + "=" * 60)
print("FINAL RESULTS")
print("=" * 60)

print("Simulation time:", state.time)
print("Horizontal position:", state.x)
print("Vertical position:", state.y)
print("Horizontal velocity:", state.vx)
print("Vertical velocity:", state.vy)
print("Orientation:", math.degrees(state.theta))
print("Angular velocity:", state.omega)
print("Remaining fuel:", state.fuel)
print("Final mass:", state.get_mass(config))

# ==========================================
# VALIDATION
# ==========================================

assert state.x != 0
assert state.vx != 0

assert state.theta != 0
assert state.omega != 0

assert state.y > 0

print("\nCOMBINED MOTION TEST PASSED")