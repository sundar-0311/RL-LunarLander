from estimation import DirectEstimator, EstimatedState

from sensors.altimeter import AltimeterReading
from sensors.velocity_sensor import VelocityReading
from sensors.gyroscope import GyroscopeReading


print("=" * 55)
print("DIRECT STATE ESTIMATOR VALIDATION")
print("=" * 55)


# ============================================
# TEST 1: INITIALIZATION
# ============================================

print("\nTEST 1: ESTIMATOR INITIALIZATION")

estimator = DirectEstimator()

state = estimator.estimated_state

assert state.x == 0.0
assert state.y == 0.0
assert state.vx == 0.0
assert state.vy == 0.0
assert state.theta == 0.0
assert state.omega == 0.0

print("Estimator initialized correctly.")
print("RESULT: PASS")


# ============================================
# TEST 2: SENSOR MEASUREMENTS
# ============================================

print("\nTEST 2: SENSOR MEASUREMENTS")

estimator = DirectEstimator()

altimeter = AltimeterReading(
    measured_altitude=100.0
)

horizontal = VelocityReading(
    measured_velocity=2.0,
    axis="horizontal"
)

vertical = VelocityReading(
    measured_velocity=-5.0,
    axis="vertical"
)

gyro = GyroscopeReading(
    measured_angular_velocity=0.02
)

state = estimator.update(
    altimeter,
    horizontal,
    vertical,
    gyro,
    dt=0.02
)

assert state.y == 100.0
assert state.vx == 2.0
assert state.vy == -5.0
assert state.omega == 0.02

print(f"Estimated altitude: {state.y:.4f} m")
print(f"Estimated VX: {state.vx:.4f} m/s")
print(f"Estimated VY: {state.vy:.4f} m/s")
print(f"Estimated Omega: {state.omega:.4f} rad/s")

print("RESULT: PASS")


# ============================================
# TEST 3: HORIZONTAL POSITION INTEGRATION
# ============================================

print("\nTEST 3: HORIZONTAL POSITION")

estimator = DirectEstimator(
    initial_state=EstimatedState(x=10.0)
)

state = estimator.update(
    AltimeterReading(100.0),
    VelocityReading(2.0, "horizontal"),
    VelocityReading(0.0, "vertical"),
    GyroscopeReading(0.0),
    dt=0.02
)

print(f"Expected X: 10.04 m")
print(f"Estimated X: {state.x:.4f} m")

assert abs(state.x - 10.04) < 1e-9

print("RESULT: PASS")


# ============================================
# TEST 4: ORIENTATION INTEGRATION
# ============================================

print("\nTEST 4: ORIENTATION ESTIMATION")

estimator = DirectEstimator(
    initial_state=EstimatedState(theta=0.1)
)

state = estimator.update(
    AltimeterReading(100.0),
    VelocityReading(0.0, "horizontal"),
    VelocityReading(0.0, "vertical"),
    GyroscopeReading(0.02),
    dt=0.02
)

print(f"Expected Theta: 0.1004 rad")
print(f"Estimated Theta: {state.theta:.6f} rad")

assert abs(state.theta - 0.1004) < 1e-9

print("RESULT: PASS")


# ============================================
# TEST 5: GROUND-RELATIVE ALTITUDE
# ============================================

print("\nTEST 5: GROUND-RELATIVE ALTITUDE")

estimator = DirectEstimator()

state = estimator.update(
    AltimeterReading(100.0),
    VelocityReading(0.0, "horizontal"),
    VelocityReading(0.0, "vertical"),
    GyroscopeReading(0.0),
    dt=0.02,
    ground_y=50.0
)

print(f"Measured altitude: 100.0 m")
print(f"Ground height: 50.0 m")
print(f"Estimated world Y: {state.y:.4f} m")

assert state.y == 150.0

print("RESULT: PASS")


# ============================================
# TEST 6: TIME UPDATE
# ============================================

print("\nTEST 6: TIME UPDATE")

estimator = DirectEstimator()

for _ in range(5):

    estimator.update(
        AltimeterReading(100.0),
        VelocityReading(0.0, "horizontal"),
        VelocityReading(0.0, "vertical"),
        GyroscopeReading(0.0),
        dt=0.02
    )

state = estimator.estimated_state

print(f"Expected time: 0.10 s")
print(f"Estimated time: {state.time:.4f} s")

assert abs(state.time - 0.1) < 1e-9

print("RESULT: PASS")


# ============================================
# TEST 7: INVALID TIMESTEP
# ============================================

print("\nTEST 7: INVALID TIMESTEP")

estimator = DirectEstimator()

try:

    estimator.update(
        AltimeterReading(100.0),
        VelocityReading(0.0, "horizontal"),
        VelocityReading(0.0, "vertical"),
        GyroscopeReading(0.0),
        dt=-0.02
    )

    print("RESULT: FAIL")

except ValueError:

    print("Invalid timestep correctly rejected.")
    print("RESULT: PASS")


# ============================================
# FINAL
# ============================================

print("\n" + "=" * 55)
print("ALL DIRECT ESTIMATOR TESTS COMPLETED")
print("=" * 55)