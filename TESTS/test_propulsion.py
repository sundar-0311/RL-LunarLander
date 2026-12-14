from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from physics.propulsion import update_propulsion


config = SpacecraftConfig()

print("=" * 50)
print("VARIABLE-MASS PROPULSION TEST")
print("=" * 50)


# ==========================================
# TEST 1: FULL THROTTLE
# ==========================================

print("\nTEST 1: FULL THROTTLE")

state = SpacecraftState(fuel=200)

result = update_propulsion(state, config, 1.0)

print("Expected thrust: 2000 N")
print("Actual thrust:", result["thrust"])

print("Expected fuel consumed: 0.1 kg")
print("Actual fuel consumed:", result["fuel_consumed"])

print("Expected remaining fuel: 199.9 kg")
print("Actual remaining fuel:", result["remaining_fuel"])

print("Updated spacecraft mass:", result["mass"])


# ==========================================
# TEST 2: HALF THROTTLE
# ==========================================

print("\nTEST 2: HALF THROTTLE")

state = SpacecraftState(fuel=200)

result = update_propulsion(state, config, 0.5)

print("Expected thrust: 1000 N")
print("Actual thrust:", result["thrust"])

print("Expected fuel consumed: 0.05 kg")
print("Actual fuel consumed:", result["fuel_consumed"])

print("Expected remaining fuel: 199.95 kg")
print("Actual remaining fuel:", result["remaining_fuel"])


# ==========================================
# TEST 3: ENGINE OFF
# ==========================================

print("\nTEST 3: ENGINE OFF")

state = SpacecraftState(fuel=200)

result = update_propulsion(state, config, 0.0)

print("Expected thrust: 0 N")
print("Actual thrust:", result["thrust"])

print("Expected fuel consumed: 0 kg")
print("Actual fuel consumed:", result["fuel_consumed"])

print("Remaining fuel:", result["remaining_fuel"])


# ==========================================
# TEST 4: LOW FUEL
# ==========================================

print("\nTEST 4: LOW FUEL")

state = SpacecraftState(fuel=0.05)

result = update_propulsion(state, config, 1.0)

print("Expected thrust: 2000 N (during burn)")
print("Actual calculated thrust:", result["thrust"])

print("Expected fuel consumed: 0.05 kg")
print("Actual fuel consumed:", result["fuel_consumed"])

print("Expected remaining fuel: 0 kg")
print("Actual remaining fuel:", result["remaining_fuel"])

print("Expected actual burn time: 0.01 seconds")
print("Actual burn time:", result["actual_burn_time"])


# ==========================================
# TEST 5: EMPTY FUEL TANK
# ==========================================

print("\nTEST 5: EMPTY FUEL TANK")

state = SpacecraftState(fuel=0)

result = update_propulsion(state, config, 1.0)

print("Expected thrust: 0 N")
print("Actual thrust:", result["thrust"])

print("Expected fuel consumed: 0 kg")
print("Actual fuel consumed:", result["fuel_consumed"])

print("Remaining fuel:", result["remaining_fuel"])


# ==========================================
# TEST 6: INVALID THROTTLE
# ==========================================

print("\nTEST 6: INVALID THROTTLE")

state = SpacecraftState(fuel=200)

try:
    update_propulsion(state, config, 1.5)
    print("FAILED: Invalid throttle was accepted")

except ValueError:
    print("PASSED: Invalid throttle correctly rejected")


# ==========================================
# TEST 7: NEGATIVE THROTTLE
# ==========================================

print("\nTEST 7: NEGATIVE THROTTLE")

state = SpacecraftState(fuel=200)

try:
    update_propulsion(state, config, -0.5)
    print("FAILED: Negative throttle was accepted")

except ValueError:
    print("PASSED: Negative throttle correctly rejected")


# ==========================================
# FINAL RESULT
# ==========================================

print("\n" + "=" * 50)
print("ALL PROPULSION TESTS COMPLETED")
print("=" * 50)
