from spacecraft.state import SpacecraftState

from sensors.gyroscope import Gyroscope


print("=" * 50)
print("GYROSCOPE SENSOR VALIDATION")
print("=" * 50)


# =====================================================
# TEST 1: CLOCKWISE ROTATION
# =====================================================

print("\nTEST 1: CLOCKWISE ROTATION")
print("-" * 40)

state = SpacecraftState(omega=0.10)

sensor = Gyroscope(noise_std=0.0)

reading = sensor.measure(state)

print(f"Actual omega: {state.omega} rad/s")

print(
    f"Measured omega: "
    f"{reading.measured_angular_velocity} rad/s"
)

assert reading.measured_angular_velocity == 0.10

print("RESULT: PASS")


# =====================================================
# TEST 2: COUNTERCLOCKWISE ROTATION
# =====================================================

print("\nTEST 2: COUNTERCLOCKWISE ROTATION")
print("-" * 40)

state = SpacecraftState(omega=-0.10)

reading = sensor.measure(state)

print(f"Actual omega: {state.omega} rad/s")

print(
    f"Measured omega: "
    f"{reading.measured_angular_velocity} rad/s"
)

assert reading.measured_angular_velocity == -0.10

print("RESULT: PASS")


# =====================================================
# TEST 3: STATIONARY ROTATION
# =====================================================

print("\nTEST 3: ZERO ANGULAR VELOCITY")
print("-" * 40)

state = SpacecraftState(omega=0.0)

reading = sensor.measure(state)

print(f"Actual omega: {state.omega} rad/s")

print(
    f"Measured omega: "
    f"{reading.measured_angular_velocity} rad/s"
)

assert reading.measured_angular_velocity == 0.0

print("RESULT: PASS")


# =====================================================
# TEST 4: SENSOR BIAS
# =====================================================

print("\nTEST 4: SENSOR BIAS")
print("-" * 40)

state = SpacecraftState(omega=0.10)

sensor = Gyroscope(
    noise_std=0.0,
    bias=0.02
)

reading = sensor.measure(state)

print(f"Actual omega: {state.omega} rad/s")
print(f"Sensor bias: {sensor.bias} rad/s")

print(
    f"Measured omega: "
    f"{reading.measured_angular_velocity} rad/s"
)

assert abs(
    reading.measured_angular_velocity - 0.12
) < 1e-9

print("RESULT: PASS")


# =====================================================
# TEST 5: GAUSSIAN NOISE
# =====================================================

print("\nTEST 5: GAUSSIAN NOISE")
print("-" * 40)

state = SpacecraftState(omega=0.10)

sensor = Gyroscope(
    noise_std=0.01,
    bias=0.0,
    seed=42
)

for i in range(5):

    reading = sensor.measure(state)

    print(
        f"Reading {i + 1}: "
        f"{reading.measured_angular_velocity:.5f} rad/s"
    )

    assert reading.measured_angular_velocity != 0.10

print("RESULT: PASS")


# =====================================================
# TEST 6: COMBINED BIAS AND NOISE
# =====================================================

print("\nTEST 6: BIAS + NOISE")
print("-" * 40)

state = SpacecraftState(omega=-0.10)

sensor = Gyroscope(
    noise_std=0.005,
    bias=0.01,
    seed=42
)

for i in range(5):

    reading = sensor.measure(state)

    print(
        f"Reading {i + 1}: "
        f"{reading.measured_angular_velocity:.5f} rad/s"
    )

print("RESULT: PASS")


# =====================================================
# TEST 7: INVALID NOISE
# =====================================================

print("\nTEST 7: INVALID NOISE")
print("-" * 40)

try:

    Gyroscope(noise_std=-0.1)

    assert False, "Expected ValueError"

except ValueError:

    print("Negative noise correctly rejected.")

    print("RESULT: PASS")


# =====================================================
# FINAL RESULT
# =====================================================

print("\n" + "=" * 50)
print("ALL GYROSCOPE TESTS COMPLETED")
print("=" * 50)