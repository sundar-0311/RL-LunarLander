from estimation import (
    EstimatedState,
    ComplementaryFilter
)

from sensors.altimeter import AltimeterReading
from sensors.velocity_sensor import VelocityReading
from sensors.accelerometer import AccelerometerReading
from sensors.gyroscope import GyroscopeReading


print("=" * 55)
print("COMPLEMENTARY FILTER VALIDATION")
print("=" * 55)


# ============================================
# TEST 1: INITIALIZATION
# ============================================

print("\nTEST 1: FILTER INITIALIZATION")

filter = ComplementaryFilter(alpha=0.98)

assert filter.alpha == 0.98
assert filter.estimated_state.vx == 0.0

print("Filter initialized correctly.")
print("RESULT: PASS")


# ============================================
# TEST 2: BODY TO WORLD TRANSFORMATION
# ============================================

print("\nTEST 2: BODY TO WORLD TRANSFORMATION")

fx, fy = ComplementaryFilter.body_to_world(
    3.0,
    0.0,
    0.0
)

assert abs(fx - 3.0) < 1e-9
assert abs(fy) < 1e-9

print(f"World FX: {fx}")
print(f"World FY: {fy}")
print("RESULT: PASS")


# ============================================
# TEST 3: FREE FALL
# ============================================

print("\nTEST 3: FREE FALL")

filter = ComplementaryFilter(alpha=0.98)

state = filter.update(
    AltimeterReading(100.0),
    VelocityReading(0.0, "horizontal"),
    VelocityReading(-1.0, "vertical"),
    AccelerometerReading(0.0, 0.0),
    GyroscopeReading(0.0),
    dt=0.02,
    gravity=1.62
)

# Free fall means zero specific force.
# Velocity prediction remains unchanged.
# The filter corrects it using direct velocity.

expected_vy = -0.051752

assert abs(state.vy - expected_vy) < 1e-9

print(f"Expected VY: {expected_vy:.6f} m/s")
print(f"Estimated VY: {state.vy:.6f} m/s")

print(f"Estimated VY: {state.vy:.6f} m/s")
print("RESULT: PASS")


# ============================================
# TEST 4: HORIZONTAL ACCELERATION
# ============================================

print("\nTEST 4: HORIZONTAL ACCELERATION")

filter = ComplementaryFilter(
    alpha=0.98,
    initial_state=EstimatedState()
)

state = filter.update(
    AltimeterReading(100.0),
    VelocityReading(0.0, "horizontal"),
    VelocityReading(0.0, "vertical"),
    AccelerometerReading(2.0, 1.62),
    GyroscopeReading(0.0),
    dt=0.02
)

expected_vx = 0.98 * (2.0 * 0.02)

assert abs(state.vx - expected_vx) < 1e-9

print(f"Expected VX: {expected_vx:.6f} m/s")
print(f"Estimated VX: {state.vx:.6f} m/s")
print("RESULT: PASS")


# ============================================
# TEST 5: VELOCITY SENSOR CORRECTION
# ============================================

print("\nTEST 5: VELOCITY CORRECTION")

filter = ComplementaryFilter(alpha=0.98)

state = filter.update(
    AltimeterReading(100.0),
    VelocityReading(5.0, "horizontal"),
    VelocityReading(0.0, "vertical"),
    AccelerometerReading(0.0, 1.62),
    GyroscopeReading(0.0),
    dt=0.02
)

expected_vx = 0.98 * 0.0 + 0.02 * 5.0

assert abs(state.vx - expected_vx) < 1e-9

print(f"Expected VX: {expected_vx:.6f} m/s")
print(f"Estimated VX: {state.vx:.6f} m/s")
print("RESULT: PASS")


# ============================================
# TEST 6: INVALID ALPHA
# ============================================

print("\nTEST 6: INVALID ALPHA")

try:

    ComplementaryFilter(alpha=1.5)

    print("RESULT: FAIL")

except ValueError:

    print("Invalid alpha correctly rejected.")
    print("RESULT: PASS")


# ============================================
# TEST 7: INVALID TIMESTEP
# ============================================

print("\nTEST 7: INVALID TIMESTEP")

filter = ComplementaryFilter()

try:

    filter.update(
        AltimeterReading(100.0),
        VelocityReading(0.0, "horizontal"),
        VelocityReading(0.0, "vertical"),
        AccelerometerReading(0.0, 1.62),
        GyroscopeReading(0.0),
        dt=0.0
    )

    print("RESULT: FAIL")

except ValueError:

    print("Invalid timestep correctly rejected.")
    print("RESULT: PASS")


print("\n" + "=" * 55)
print("ALL COMPLEMENTARY FILTER TESTS COMPLETED")
print("=" * 55)