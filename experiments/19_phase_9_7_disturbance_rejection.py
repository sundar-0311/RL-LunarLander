import sys
from pathlib import Path
import math

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from spacecraft.configuration import SpacecraftConfig
import matplotlib.pyplot as plt

from spacecraft.state import SpacecraftState

from estimation.estimated_state import EstimatedState
from estimation.sensor_estimator import SensorEstimator

from sensors.sensor_suite import SensorSuite
from sensors.accelerometer import Accelerometer
from sensors.gyroscope import Gyroscope

from control.attitude_controller import AttitudeController
from control.rcs_actuator_mapper import RCSActuatorMapper

from physics.rotation import update_rotation


# =====================================================
# CONFIGURATION
# =====================================================

config = SpacecraftConfig()

DT = config.dt
SIMULATION_DURATION = 40.0

TARGET_ANGLE = 0.0

INITIAL_ANGLE = 0.0

# External disturbance configuration
DISTURBANCE_START = 5.0
DISTURBANCE_END = 6.0

DISTURBANCE_TORQUE = 20.0

TOTAL_STEPS = int(SIMULATION_DURATION / DT)


# =====================================================
# INITIAL SPACECRAFT STATE
# =====================================================

spacecraft = SpacecraftState(
    x=0.0,
    y=100.0,
    theta=INITIAL_ANGLE,
    omega=0.0
)


# =====================================================
# INITIAL ESTIMATED STATE
# =====================================================

initial_estimate = EstimatedState(
    x=spacecraft.x,
    y=spacecraft.y,
    vx=spacecraft.vx,
    vy=spacecraft.vy,
    theta=spacecraft.theta,
    omega=spacecraft.omega,
    time=spacecraft.time
)


# =====================================================
# SENSOR CONFIGURATION
# =====================================================

accelerometer = Accelerometer(
    noise_std=0.0,
    bias_x=0.0,
    bias_y=0.0
)

gyroscope = Gyroscope(
    noise_std=0.0,
    bias=0.0
)

sensor_suite = SensorSuite(
    accelerometer=accelerometer,
    gyroscope=gyroscope
)

sensor_estimator = SensorEstimator(
    sensor_suite=sensor_suite,
    initial_state=initial_estimate
)


# =====================================================
# ATTITUDE CONTROLLER
# =====================================================

attitude_controller = AttitudeController(
    angle_kp=0.1,
    angle_ki=0.0,
    angle_kd=0.0,

    rate_kp=1.0,
    rate_ki=0.0,
    rate_kd=0.0,

    max_angular_velocity=0.5,
    max_angular_acceleration=0.1
)


# =====================================================
# RCS ACTUATOR
# =====================================================

rcs_mapper = RCSActuatorMapper()


# =====================================================
# TELEMETRY
# =====================================================

telemetry = []


# =====================================================
# SIMULATION LOOP
# =====================================================

for step in range(TOTAL_STEPS):

    current_time = spacecraft.time

    # ---------------------------------------------
    # STEP 1: CONTROLLER USES ESTIMATED STATE
    # ---------------------------------------------

    estimated_state = sensor_estimator.estimated_state

    desired_alpha = attitude_controller.update(
        target_angle=TARGET_ANGLE,
        estimated_state=estimated_state,
        dt=DT
    )

    # ---------------------------------------------
    # STEP 2: MAP COMMAND TO RCS THRUSTERS
    # ---------------------------------------------

    rcs_result = rcs_mapper.update(
        desired_angular_acceleration=desired_alpha,
        state=spacecraft,
        config=config
    )

    rcs_torque = rcs_result["actual_torque"]

    # ---------------------------------------------
    # STEP 3: APPLY EXTERNAL DISTURBANCE
    # ---------------------------------------------

    if DISTURBANCE_START <= current_time < DISTURBANCE_END:
        disturbance_torque = DISTURBANCE_TORQUE
    else:
        disturbance_torque = 0.0

    # ---------------------------------------------
    # STEP 4: CALCULATE NET TORQUE
    # ---------------------------------------------

    net_torque = rcs_torque + disturbance_torque

    # ---------------------------------------------
    # STEP 5: UPDATE ROTATIONAL PHYSICS
    # ---------------------------------------------

    update_rotation(
        state=spacecraft,
        config=config,
        torque=net_torque,
        dt=DT
    )

    spacecraft.time += DT

    # ---------------------------------------------
    # STEP 6: UPDATE SENSOR ESTIMATOR
    # ---------------------------------------------

    estimator_result = sensor_estimator.update(
        spacecraft_state=spacecraft,
        ax=0.0,
        ay=0.0,
        dt=DT,
        gravity=config.lunar_gravity,
        ground_y=config.ground_height
    )

    estimated_state = estimator_result.estimated_state

    # ---------------------------------------------
    # STEP 7: RECORD TELEMETRY
    # ---------------------------------------------

    telemetry.append({

        "time": spacecraft.time,

        "actual_theta": spacecraft.theta,

        "estimated_theta": estimated_state.theta,

        "actual_omega": spacecraft.omega,

        "estimated_omega": estimated_state.omega,

        "desired_alpha": desired_alpha,

        "rcs_torque": rcs_torque,

        "disturbance_torque": disturbance_torque,

        "net_torque": net_torque,

        "duty_cycle": rcs_result["duty_cycle"],

        "thrusters": rcs_result["active_thrusters"]

    })


# =====================================================
# RESULTS
# =====================================================

initial_error = abs(INITIAL_ANGLE - TARGET_ANGLE)

final_angle_error = abs(
    spacecraft.theta - TARGET_ANGLE
)

final_omega = abs(spacecraft.omega)

maximum_angle = max(
    abs(row["actual_theta"])
    for row in telemetry
)

maximum_angular_velocity = max(
    abs(row["actual_omega"])
    for row in telemetry
)

disturbance_samples = [
    row for row in telemetry
    if row["disturbance_torque"] != 0.0
]

rcs_firing_steps = sum(
    1 for row in telemetry
    if any(row["thrusters"].values())
)


# =====================================================
# PRINT RESULTS
# =====================================================

print("=" * 60)
print("PHASE 9.7 - DISTURBANCE REJECTION")
print("=" * 60)

print(f"Simulation duration       : {SIMULATION_DURATION:.2f} s")
print(f"Initial angle             : {math.degrees(INITIAL_ANGLE):.4f} degrees")
print(f"Target angle              : {math.degrees(TARGET_ANGLE):.4f} degrees")

print("\nDISTURBANCE")
print("-" * 60)

print(f"Disturbance start         : {DISTURBANCE_START:.2f} s")
print(f"Disturbance end           : {DISTURBANCE_END:.2f} s")
print(f"Disturbance torque        : {DISTURBANCE_TORQUE:.2f} N.m")
print(f"Disturbance duration      : {len(disturbance_samples) * DT:.2f} s")

print("\nRESULTS")
print("-" * 60)

print(f"Final actual angle        : {math.degrees(spacecraft.theta):.6f} degrees")
print(f"Final estimated angle     : {math.degrees(estimated_state.theta):.6f} degrees")

print(f"Final actual omega        : {spacecraft.omega:.8f} rad/s")
print(f"Final estimated omega     : {estimated_state.omega:.8f} rad/s")

print(f"Maximum angular deviation : {math.degrees(maximum_angle):.6f} degrees")
print(f"Maximum angular velocity  : {maximum_angular_velocity:.8f} rad/s")

print(f"Final attitude error      : {math.degrees(final_angle_error):.6f} degrees")

print(f"RCS firing steps          : {rcs_firing_steps}")


# =====================================================
# VALIDATION
# =====================================================

print("\nVALIDATION")
print("-" * 60)

estimation_error = abs(
    spacecraft.theta - estimated_state.theta
)

print(
    "DISTURBANCE APPLIED:",
    "PASS" if disturbance_samples else "FAIL"
)

print(
    "ESTIMATOR TRACKING:",
    "PASS" if estimation_error < math.radians(0.1) else "CHECK"
)

print(
    "RCS ACTIVATION:",
    "PASS" if rcs_firing_steps > 0 else "FAIL"
)

print(
    "FINAL ANGULAR VELOCITY:",
    "PASS" if final_omega < 0.01 else "CHECK"
)

print("\nPHASE 9.7 SIMULATION COMPLETED")
print("=" * 60)

# =====================================================
# PHASE 9.7 - DISTURBANCE RESPONSE VISUALIZATION
# =====================================================

# Extract telemetry
time_values = [
    row["time"] for row in telemetry
]

actual_theta = [
    math.degrees(row["actual_theta"])
    for row in telemetry
]

estimated_theta = [
    math.degrees(row["estimated_theta"])
    for row in telemetry
]

actual_omega = [
    row["actual_omega"]
    for row in telemetry
]

estimated_omega = [
    row["estimated_omega"]
    for row in telemetry
]

rcs_torque = [
    row["rcs_torque"]
    for row in telemetry
]

disturbance_torque = [
    row["disturbance_torque"]
    for row in telemetry
]

net_torque = [
    row["net_torque"]
    for row in telemetry
]


# =====================================================
# GRAPH 1: SPACECRAFT ORIENTATION
# =====================================================

plt.figure(figsize=(12, 6))

plt.plot(
    time_values,
    actual_theta,
    label="Actual Orientation",
    linewidth=2
)

plt.plot(
    time_values,
    estimated_theta,
    label="Estimated Orientation",
    linestyle="--"
)

plt.axhline(
    0,
    linestyle=":",
    label="Target Orientation"
)

plt.axvspan(
    DISTURBANCE_START,
    DISTURBANCE_END,
    alpha=0.2,
    label="Disturbance Interval"
)

plt.title("Phase 9.7 - Attitude Response")
plt.xlabel("Time (seconds)")
plt.ylabel("Orientation (degrees)")

plt.grid(True)
plt.legend()
plt.tight_layout()


# =====================================================
# GRAPH 2: ANGULAR VELOCITY
# =====================================================

plt.figure(figsize=(12, 6))

plt.plot(
    time_values,
    actual_omega,
    label="Actual Angular Velocity",
    linewidth=2
)

plt.plot(
    time_values,
    estimated_omega,
    label="Estimated Angular Velocity",
    linestyle="--"
)

plt.axhline(
    0,
    linestyle=":",
    label="Target Angular Velocity"
)

plt.axvspan(
    DISTURBANCE_START,
    DISTURBANCE_END,
    alpha=0.2,
    label="Disturbance Interval"
)

plt.title("Phase 9.7 - Angular Velocity Response")
plt.xlabel("Time (seconds)")
plt.ylabel("Angular Velocity (rad/s)")

plt.grid(True)
plt.legend()
plt.tight_layout()


# =====================================================
# GRAPH 3: TORQUE RESPONSE
# =====================================================

plt.figure(figsize=(12, 6))

plt.plot(
    time_values,
    rcs_torque,
    label="RCS Control Torque",
    linewidth=2
)

plt.plot(
    time_values,
    disturbance_torque,
    label="External Disturbance Torque",
    linestyle="--"
)

plt.plot(
    time_values,
    net_torque,
    label="Net Torque",
    linewidth=1.5
)

plt.axhline(
    0,
    linestyle=":"
)

plt.axvspan(
    DISTURBANCE_START,
    DISTURBANCE_END,
    alpha=0.2,
    label="Disturbance Interval"
)

plt.title("Phase 9.7 - Torque Response")
plt.xlabel("Time (seconds)")
plt.ylabel("Torque (N.m)")

plt.grid(True)
plt.legend()
plt.tight_layout()


# =====================================================
# DISPLAY ALL GRAPHS
# =====================================================

plt.show()