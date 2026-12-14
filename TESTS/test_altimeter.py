from sensors.altimeter import Altimeter


print("=" * 50)
print("ALTIMETER SENSOR VALIDATION")
print("=" * 50)


# =====================================================
# TEST 1: EXACT ALTITUDE WITHOUT NOISE
# =====================================================

print("\nTEST 1: EXACT ALTITUDE")
print("-" * 40)

altimeter = Altimeter(noise_std=0.0)

reading = altimeter.measure(
    spacecraft_y=100.0,
    ground_y=0.0
)

print("Expected altitude: 100.0 m")
print(
    f"Measured altitude: "
    f"{reading.measured_altitude:.4f} m"
)

assert reading.measured_altitude == 100.0

print("RESULT: PASS")


# =====================================================
# TEST 2: NON-ZERO GROUND ELEVATION
# =====================================================

print("\nTEST 2: GROUND-RELATIVE ALTITUDE")
print("-" * 40)

reading = altimeter.measure(
    spacecraft_y=150.0,
    ground_y=50.0
)

print("Spacecraft Y: 150 m")
print("Ground Y: 50 m")

print(
    f"Measured altitude: "
    f"{reading.measured_altitude:.4f} m"
)

assert reading.measured_altitude == 100.0

print("RESULT: PASS")


# =====================================================
# TEST 3: SENSOR NOISE
# =====================================================

print("\nTEST 3: GAUSSIAN SENSOR NOISE")
print("-" * 40)

altimeter = Altimeter(
    noise_std=0.5,
    seed=42
)

actual_altitude = 100.0

for i in range(5):

    reading = altimeter.measure(
        spacecraft_y=actual_altitude,
        ground_y=0.0
    )

    print(
        f"Reading {i + 1}: "
        f"{reading.measured_altitude:.4f} m"
    )

    assert reading.measured_altitude != actual_altitude

print("RESULT: PASS")


# =====================================================
# TEST 4: DIFFERENT ALTITUDES
# =====================================================

print("\nTEST 4: ALTITUDE VARIATION")
print("-" * 40)

altimeter = Altimeter(noise_std=0.0)

test_altitudes = [
    200.0,
    150.0,
    100.0,
    50.0,
    10.0,
    1.0
]

for altitude in test_altitudes:

    reading = altimeter.measure(
        spacecraft_y=altitude,
        ground_y=0.0
    )

    print(
        f"Actual: {altitude:6.2f} m | "
        f"Measured: {reading.measured_altitude:6.2f} m"
    )

    assert reading.measured_altitude == altitude

print("RESULT: PASS")


# =====================================================
# TEST 5: INVALID ALTITUDE
# =====================================================

print("\nTEST 5: INVALID ALTITUDE")
print("-" * 40)

try:

    altimeter.measure(
        spacecraft_y=10.0,
        ground_y=20.0
    )

    assert False, "Expected ValueError"

except ValueError:

    print("Below-ground position correctly rejected.")

    print("RESULT: PASS")


# =====================================================
# TEST 6: INVALID NOISE
# =====================================================

print("\nTEST 6: INVALID NOISE")
print("-" * 40)

try:

    Altimeter(noise_std=-1.0)

    assert False, "Expected ValueError"

except ValueError:

    print("Negative noise correctly rejected.")

    print("RESULT: PASS")


# =====================================================
# FINAL RESULT
# =====================================================

print("\n" + "=" * 50)
print("ALL ALTIMETER TESTS COMPLETED")
print("=" * 50)