from spacecraft.state import SpacecraftState

from sensors.velocity_sensor import VelocitySensor


print("=" * 50)
print("VELOCITY SENSOR VALIDATION")
print("=" * 50)


# =====================================================
# TEST 1: POSITIVE VERTICAL VELOCITY
# =====================================================

print("\nTEST 1: ASCENDING SPACECRAFT")
print("-" * 40)

state = SpacecraftState(vy=5.0)

sensor = VelocitySensor(noise_std=0.0)

reading = sensor.measure_vertical(state)

print(f"Actual velocity: {state.vy} m/s")
print(f"Measured velocity: {reading.measured_velocity} m/s")

assert reading.measured_velocity == 5.0

print("RESULT: PASS")


# =====================================================
# TEST 2: NEGATIVE VERTICAL VELOCITY
# =====================================================

print("\nTEST 2: DESCENDING SPACECRAFT")
print("-" * 40)

state = SpacecraftState(vy=-5.0)

reading = sensor.measure_vertical(state)

print(f"Actual velocity: {state.vy} m/s")
print(f"Measured velocity: {reading.measured_velocity} m/s")

assert reading.measured_velocity == -5.0

print("RESULT: PASS")


# =====================================================
# TEST 3: STATIONARY SPACECRAFT
# =====================================================

print("\nTEST 3: STATIONARY SPACECRAFT")
print("-" * 40)

state = SpacecraftState(vy=0.0)

reading = sensor.measure_vertical(state)

print(f"Actual velocity: {state.vy} m/s")
print(f"Measured velocity: {reading.measured_velocity} m/s")

assert reading.measured_velocity == 0.0

print("RESULT: PASS")


# =====================================================
# TEST 4: HORIZONTAL VELOCITY
# =====================================================

print("\nTEST 4: HORIZONTAL MOVEMENT")
print("-" * 40)

state = SpacecraftState(vx=3.5)

reading = sensor.measure_horizontal(state)

print(f"Actual velocity: {state.vx} m/s")
print(f"Measured velocity: {reading.measured_velocity} m/s")

assert reading.measured_velocity == 3.5

print("RESULT: PASS")


# =====================================================
# TEST 5: NEGATIVE HORIZONTAL VELOCITY
# =====================================================

print("\nTEST 5: NEGATIVE HORIZONTAL MOVEMENT")
print("-" * 40)

state = SpacecraftState(vx=-3.5)

reading = sensor.measure_horizontal(state)

print(f"Actual velocity: {state.vx} m/s")
print(f"Measured velocity: {reading.measured_velocity} m/s")

assert reading.measured_velocity == -3.5

print("RESULT: PASS")


# =====================================================
# TEST 6: GAUSSIAN NOISE
# =====================================================

print("\nTEST 6: GAUSSIAN NOISE")
print("-" * 40)

state = SpacecraftState(vy=-5.0)

sensor = VelocitySensor(
    noise_std=0.2,
    seed=42
)

for i in range(5):

    reading = sensor.measure_vertical(state)

    print(
        f"Reading {i + 1}: "
        f"{reading.measured_velocity:.4f} m/s"
    )

    assert reading.measured_velocity != -5.0

print("RESULT: PASS")


# =====================================================
# TEST 7: INVALID NOISE
# =====================================================

print("\nTEST 7: INVALID NOISE")
print("-" * 40)

try:

    VelocitySensor(noise_std=-1.0)

    assert False, "Expected ValueError"

except ValueError:

    print("Negative noise correctly rejected.")

    print("RESULT: PASS")


# =====================================================
# FINAL RESULT
# =====================================================

print("\n" + "=" * 50)
print("ALL VELOCITY SENSOR TESTS COMPLETED")
print("=" * 50)