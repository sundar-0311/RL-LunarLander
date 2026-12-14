from sensors.accelerometer import Accelerometer

import math


print("=" * 55)
print("ACCELEROMETER SENSOR VALIDATION")
print("=" * 55)


TOL = 1e-9

GRAVITY = 1.62


# =====================================================
# TEST 1: FREE FALL
# =====================================================

print("\nTEST 1: FREE FALL")
print("-" * 40)

sensor = Accelerometer()

reading = sensor.measure(
    ax=0.0,
    ay=-GRAVITY,
    theta=0.0,
    gravity=GRAVITY
)

print(f"Specific force X: {reading.specific_force_x}")
print(f"Specific force Y: {reading.specific_force_y}")

assert abs(reading.specific_force_x) < TOL
assert abs(reading.specific_force_y) < TOL

print("RESULT: PASS")


# =====================================================
# TEST 2: RESTING ON LUNAR SURFACE
# =====================================================

print("\nTEST 2: RESTING SPACECRAFT")
print("-" * 40)

reading = sensor.measure(
    ax=0.0,
    ay=0.0,
    theta=0.0,
    gravity=GRAVITY
)

print(f"Specific force Y: {reading.specific_force_y}")

assert abs(
    reading.specific_force_y - GRAVITY
) < TOL

print("RESULT: PASS")


# =====================================================
# TEST 3: UPWARD ACCELERATION
# =====================================================

print("\nTEST 3: UPWARD ACCELERATION")
print("-" * 40)

reading = sensor.measure(
    ax=0.0,
    ay=2.0,
    theta=0.0,
    gravity=GRAVITY
)

print(f"Specific force Y: {reading.specific_force_y}")

assert abs(
    reading.specific_force_y - 3.62
) < TOL

print("RESULT: PASS")


# =====================================================
# TEST 4: HORIZONTAL ACCELERATION
# =====================================================

print("\nTEST 4: HORIZONTAL ACCELERATION")
print("-" * 40)

reading = sensor.measure(
    ax=3.0,
    ay=-GRAVITY,
    theta=0.0,
    gravity=GRAVITY
)

print(f"Specific force X: {reading.specific_force_x}")
print(f"Specific force Y: {reading.specific_force_y}")

assert abs(reading.specific_force_x - 3.0) < TOL
assert abs(reading.specific_force_y) < TOL

print("RESULT: PASS")


# =====================================================
# TEST 5: CLOCKWISE TILT
# =====================================================

print("\nTEST 5: CLOCKWISE TILT")
print("-" * 40)

reading = sensor.measure(
    ax=0.0,
    ay=0.0,
    theta=math.radians(30),
    gravity=GRAVITY
)

expected_x = GRAVITY * math.sin(math.radians(30))
expected_y = GRAVITY * math.cos(math.radians(30))

print(f"Measured X: {reading.specific_force_x}")
print(f"Expected X: {expected_x}")

print(f"Measured Y: {reading.specific_force_y}")
print(f"Expected Y: {expected_y}")

assert abs(
    reading.specific_force_x - expected_x
) < TOL

assert abs(
    reading.specific_force_y - expected_y
) < TOL

print("RESULT: PASS")


# =====================================================
# TEST 6: SENSOR BIAS
# =====================================================

print("\nTEST 6: SENSOR BIAS")
print("-" * 40)

sensor = Accelerometer(
    bias_x=0.1,
    bias_y=-0.2
)

reading = sensor.measure(
    ax=0.0,
    ay=-GRAVITY,
    theta=0.0,
    gravity=GRAVITY
)

print(f"Measured X: {reading.specific_force_x}")
print(f"Measured Y: {reading.specific_force_y}")

assert abs(reading.specific_force_x - 0.1) < TOL
assert abs(reading.specific_force_y + 0.2) < TOL

print("RESULT: PASS")


# =====================================================
# TEST 7: GAUSSIAN NOISE
# =====================================================

print("\nTEST 7: GAUSSIAN NOISE")
print("-" * 40)

sensor = Accelerometer(
    noise_std=0.1,
    seed=42
)

for i in range(5):

    reading = sensor.measure(
        ax=0.0,
        ay=-GRAVITY,
        theta=0.0,
        gravity=GRAVITY
    )

    print(
        f"Reading {i + 1}: "
        f"X={reading.specific_force_x:.4f}, "
        f"Y={reading.specific_force_y:.4f}"
    )

    assert (
        reading.specific_force_x != 0.0
        or reading.specific_force_y != 0.0
    )

print("RESULT: PASS")


# =====================================================
# TEST 8: INVALID NOISE
# =====================================================

print("\nTEST 8: INVALID NOISE")
print("-" * 40)

try:

    Accelerometer(noise_std=-0.1)

    assert False, "Expected ValueError"

except ValueError:

    print("Negative noise correctly rejected.")

print("RESULT: PASS")


# =====================================================
# FINAL RESULT
# =====================================================

print("\n" + "=" * 55)
print("ALL ACCELEROMETER TESTS COMPLETED")
print("=" * 55)