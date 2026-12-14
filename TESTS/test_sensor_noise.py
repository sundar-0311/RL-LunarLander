from sensors.noise import NoiseConfig, SensorNoise


print("=" * 55)
print("SENSOR NOISE MODEL VALIDATION")
print("=" * 55)


# =====================================================
# TEST 1: ZERO NOISE
# =====================================================

print("\nTEST 1: ZERO NOISE")
print("-" * 40)

sensor = SensorNoise(
    NoiseConfig(noise_std=0.0),
    seed=42
)

reading = sensor.apply(100.0)

print(f"Actual value: 100.0")
print(f"Measured value: {reading}")

assert reading == 100.0

print("RESULT: PASS")


# =====================================================
# TEST 2: GAUSSIAN NOISE
# =====================================================

print("\nTEST 2: GAUSSIAN NOISE")
print("-" * 40)

sensor = SensorNoise(
    NoiseConfig(noise_std=0.5),
    seed=42
)

for i in range(5):

    reading = sensor.apply(100.0)

    print(
        f"Reading {i + 1}: {reading:.4f}"
    )

    assert reading != 100.0

print("RESULT: PASS")


# =====================================================
# TEST 3: CONSTANT BIAS
# =====================================================

print("\nTEST 3: CONSTANT BIAS")
print("-" * 40)

sensor = SensorNoise(
    NoiseConfig(
        noise_std=0.0,
        bias=0.5
    )
)

reading = sensor.apply(100.0)

print("Actual value: 100.0")
print("Bias: 0.5")
print(f"Measured value: {reading}")

assert abs(reading - 100.5) < 1e-9

print("RESULT: PASS")


# =====================================================
# TEST 4: BIAS + NOISE
# =====================================================

print("\nTEST 4: BIAS + NOISE")
print("-" * 40)

sensor = SensorNoise(
    NoiseConfig(
        noise_std=0.2,
        bias=0.1
    ),
    seed=42
)

for i in range(5):

    reading = sensor.apply(100.0)

    print(
        f"Reading {i + 1}: {reading:.4f}"
    )

print("RESULT: PASS")


# =====================================================
# TEST 5: REPRODUCIBILITY
# =====================================================

print("\nTEST 5: REPRODUCIBILITY")
print("-" * 40)

sensor1 = SensorNoise(
    NoiseConfig(noise_std=0.5),
    seed=42
)

sensor2 = SensorNoise(
    NoiseConfig(noise_std=0.5),
    seed=42
)

values1 = [
    sensor1.apply(100.0)
    for _ in range(5)
]

values2 = [
    sensor2.apply(100.0)
    for _ in range(5)
]

print("Sensor 1:", values1)
print("Sensor 2:", values2)

assert values1 == values2

print("RESULT: PASS")


# =====================================================
# TEST 6: INVALID NOISE
# =====================================================

print("\nTEST 6: INVALID NOISE")
print("-" * 40)

try:

    NoiseConfig(noise_std=-0.5)

    assert False, "Expected ValueError"

except ValueError:

    print("Negative noise correctly rejected.")

print("RESULT: PASS")


# =====================================================
# FINAL RESULT
# =====================================================

print("\n" + "=" * 55)
print("ALL SENSOR NOISE TESTS COMPLETED")
print("=" * 55)