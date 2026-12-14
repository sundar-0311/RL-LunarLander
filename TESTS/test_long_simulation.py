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
    y=1000,
    vx=0,
    vy=0,
    theta=0,
    omega=0,
    fuel=200
)

TOTAL_STEPS = 5000

print("=" * 60)
print("LONG-DURATION SIMULATION TEST")
print("=" * 60)

print("Initial altitude:", state.y)
print("Initial fuel:", state.fuel)
print("Timestep:", config.dt)
print("Total steps:", TOTAL_STEPS)


# ==========================================
# RUN SIMULATION
# ==========================================

for step in range(TOTAL_STEPS):

    result = simulation_step(
        state,
        config,
        throttle=0.5,
        gimbal_angle=0.0
    )

    # Check numerical stability
    values = [
        state.x,
        state.y,
        state.vx,
        state.vy,
        state.theta,
        state.omega,
        state.fuel,
        state.time
    ]

    assert all(math.isfinite(value) for value in values)

    # Check physical constraints
    assert state.fuel >= 0
    assert state.get_mass(config) >= config.dry_mass

    # Print progress
    if (step + 1) % 1000 == 0:
        print(f"\nAfter {step + 1} steps:")
        print("Altitude:", state.y)
        print("Vertical velocity:", state.vy)
        print("Fuel remaining:", state.fuel)
        print("Orientation:", math.degrees(state.theta))


# ==========================================
# FINAL RESULTS
# ==========================================

print("\n" + "=" * 60)
print("FINAL SIMULATION RESULTS")
print("=" * 60)

print("Total simulation time:", state.time)
print("Final altitude:", state.y)
print("Final vertical velocity:", state.vy)
print("Final horizontal position:", state.x)
print("Final fuel:", state.fuel)
print("Final mass:", state.get_mass(config))
print("Final orientation:", math.degrees(state.theta))
print("Final angular velocity:", state.omega)

assert math.isclose(
    state.time,
    TOTAL_STEPS * config.dt,
    abs_tol=1e-8
)

print("\nLONG-DURATION TEST PASSED")