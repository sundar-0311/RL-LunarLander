# ============================================
# TEST UNIFIED SPACECRAFT STATE
# PHASE 6.6.1
# ============================================

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig


print("=" * 45)
print("UNIFIED SPACECRAFT STATE TEST")
print("=" * 45)


# ============================================
# TEST 1: INITIALIZE CONFIGURATION
# ============================================

config = SpacecraftConfig()

print("\nTEST 1: CONFIGURATION")

print("Dry Mass:", config.dry_mass)
print("Initial Fuel:", config.initial_fuel)
print("Maximum Thrust:", config.max_thrust)
print("Lunar Gravity:", config.lunar_gravity)


# ============================================
# TEST 2: INITIALIZE SPACECRAFT
# ============================================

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

state.validate(config)

print("\nTEST 2: INITIAL STATE")

print("Position:", state.x, state.y)
print("Velocity:", state.vx, state.vy)
print("Orientation:", state.theta)
print("Angular Velocity:", state.omega)
print("Fuel:", state.fuel)


# ============================================
# TEST 3: CALCULATE CURRENT MASS
# ============================================

mass = state.get_mass(config)

print("\nTEST 3: CURRENT MASS")

print("Dry Mass:", config.dry_mass)
print("Fuel:", state.fuel)
print("Total Mass:", mass)


# ============================================
# TEST 4: SIMULATE FUEL REDUCTION
# ============================================

state.fuel -= 50.0

mass = state.get_mass(config)

print("\nTEST 4: FUEL REDUCTION")

print("Remaining Fuel:", state.fuel)
print("Updated Mass:", mass)


# ============================================
# TEST 5: INVALID FUEL
# ============================================

print("\nTEST 5: NEGATIVE FUEL VALIDATION")

try:

    invalid_state = SpacecraftState(
        fuel=-10.0
    )

except ValueError as error:

    print("Successfully rejected:", error)


# ============================================
# TEST 6: INVALID CONFIGURATION
# ============================================

print("\nTEST 6: INVALID CONFIGURATION")

try:

    invalid_config = SpacecraftConfig(
        dry_mass=-100.0
    )

except ValueError as error:

    print("Successfully rejected:", error)


print("\n" + "=" * 45)
print("ALL BASIC TESTS COMPLETED")
print("=" * 45)