import sys
from pathlib import Path

# Add project root to Python import path
PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

import math

from spacecraft.configuration import SpacecraftConfig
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
SIMULATION_DURATION = 30.0

INITIAL_ANGLE = math.radians(10.0)
TARGET_ANGLE = 0.0

GROUND_Y = 0.0


# =====================================================
# INITIALIZE ACTUAL SPACECRAFT
# =====================================================

spacecraft = SpacecraftState(
    x=0.0,
    y=100.0,
    theta=INITIAL_ANGLE,
    omega=0.0
)


# =====================================================
# INITIALIZE ESTIMATED STATE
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
# INITIALIZE SENSOR SYSTEM
# =====================================================

sensor_suite = SensorSuite(

    accelerometer=Accelerometer(
        noise_std=0.0
    ),

    gyroscope=Gyroscope(
        noise_std=0.0
    )
)

sensor_estimator = SensorEstimator(
    sensor_suite=sensor_suite,
    initial_state=initial_estimate
)


# =====================================================
# INITIALIZE ATTITUDE CONTROLLER
# =====================================================

attitude_controller = AttitudeController(

    # Outer PID
    angle_kp=0.1,
    angle_ki=0.0,
    angle_kd=0.0,

    # Inner PID
    rate_kp=1.0,
    rate_ki=0.0,
    rate_kd=0.0,

    max_angular_velocity=0.5,
    max_angular_acceleration=0.1
)


# =====================================================
# INITIALIZE RCS ACTUATOR
# =====================================================

rcs_mapper = RCSActuatorMapper()


# =====================================================
# TELEMETRY
# =====================================================

telemetry = []

rcs_firing_steps = 0
maximum_torque = 0.0


# =====================================================
# SIMULATION LOOP
# =====================================================

total_steps = int(
    SIMULATION_DURATION / DT
)

print("=" * 65)
print("PHASE 9.6 - CLOSED LOOP ATTITUDE CONTROL")
print("=" * 65)

print(f"Initial angle : {math.degrees(INITIAL_ANGLE):.2f} degrees")
print(f"Target angle  : {math.degrees(TARGET_ANGLE):.2f} degrees")
print(f"Timestep      : {DT} seconds")
print(f"Duration      : {SIMULATION_DURATION} seconds")

print("\nStarting simulation...\n")


for step in range(total_steps):

    # -------------------------------------------------
    # STEP 1: READ ESTIMATED STATE
    # -------------------------------------------------

    estimated_state = sensor_estimator.estimated_state


    # -------------------------------------------------
    # STEP 2: ATTITUDE CONTROL
    # -------------------------------------------------

    desired_alpha = attitude_controller.update(

        target_angle=TARGET_ANGLE,

        estimated_state=estimated_state,

        dt=DT
    )


    # -------------------------------------------------
    # STEP 3: RCS ACTUATOR MAPPING
    # -------------------------------------------------

    actuator_result = rcs_mapper.update(

        desired_angular_acceleration=desired_alpha,

        state=spacecraft,

        config=config
    )


    actual_torque = actuator_result["actual_torque"]


    # -------------------------------------------------
    # STEP 4: UPDATE ROTATIONAL PHYSICS
    # -------------------------------------------------

    rotation_result = update_rotation(

        state=spacecraft,

        config=config,

        torque=actual_torque,

        dt=DT
    )


    # -------------------------------------------------
    # STEP 5: UPDATE SIMULATION TIME
    # -------------------------------------------------

    spacecraft.time += DT


    # -------------------------------------------------
    # STEP 6: SENSOR MEASUREMENTS + STATE ESTIMATION
    # -------------------------------------------------

    # Translational acceleration is zero in this
    # isolated attitude-control experiment.

    sensor_result = sensor_estimator.update(

        spacecraft_state=spacecraft,

        ax=0.0,

        ay=0.0,

        dt=DT,

        gravity=config.lunar_gravity,

        ground_y=GROUND_Y
    )


    estimated_state = sensor_result.estimated_state


    # -------------------------------------------------
    # STEP 7: RECORD TELEMETRY
    # -------------------------------------------------

    record = {

        "time": spacecraft.time,

        "actual_theta": spacecraft.theta,

        "estimated_theta": estimated_state.theta,

        "actual_omega": spacecraft.omega,

        "estimated_omega": estimated_state.omega,

        "desired_alpha": desired_alpha,

        "requested_torque": actuator_result["requested_torque"],

        "actual_torque": actual_torque,

        "duty_cycle": actuator_result["duty_cycle"],

        "active_thrusters": actuator_result["active_thrusters"],

        "force_x": actuator_result["actual_force_x"],

        "force_y": actuator_result["actual_force_y"]

    }

    telemetry.append(record)


    # -------------------------------------------------
    # STEP 8: COLLECT ACTUATOR STATISTICS
    # -------------------------------------------------

    if any(actuator_result["active_thrusters"].values()):

        rcs_firing_steps += 1

    maximum_torque = max(
        maximum_torque,
        abs(actual_torque)
    )


# =====================================================
# FINAL RESULTS
# =====================================================

final_actual_angle = spacecraft.theta

final_estimated_angle = sensor_estimator.estimated_state.theta

final_actual_omega = spacecraft.omega

final_estimated_omega = sensor_estimator.estimated_state.omega


theta_errors = [

    record["actual_theta"] - record["estimated_theta"]

    for record in telemetry

]

omega_errors = [

    record["actual_omega"] - record["estimated_omega"]

    for record in telemetry

]


theta_rmse = math.sqrt(

    sum(error ** 2 for error in theta_errors)
    / len(theta_errors)

)

omega_rmse = math.sqrt(

    sum(error ** 2 for error in omega_errors)
    / len(omega_errors)

)


# =====================================================
# DISPLAY RESULTS
# =====================================================

print("\n" + "=" * 65)
print("ATTITUDE CONTROL RESULTS")
print("=" * 65)

print(f"Simulation time       : {spacecraft.time:.2f} seconds")

print(
    f"Initial orientation   : "
    f"{math.degrees(INITIAL_ANGLE):.4f} degrees"
)

print(
    f"Final actual angle    : "
    f"{math.degrees(final_actual_angle):.6f} degrees"
)

print(
    f"Final estimated angle : "
    f"{math.degrees(final_estimated_angle):.6f} degrees"
)

print(
    f"Final actual omega    : "
    f"{final_actual_omega:.8f} rad/s"
)

print(
    f"Final estimated omega : "
    f"{final_estimated_omega:.8f} rad/s"
)

print(
    f"Final attitude error  : "
    f"{abs(math.degrees(TARGET_ANGLE - final_actual_angle)):.6f} degrees"
)

print(f"Maximum RCS torque    : {maximum_torque:.4f} N.m")

print(f"RCS firing steps      : {rcs_firing_steps}")

print(f"Theta estimation RMSE : {math.degrees(theta_rmse):.8f} degrees")

print(f"Omega estimation RMSE : {omega_rmse:.8f} rad/s")


# =====================================================
# VALIDATION
# =====================================================

initial_error = abs(INITIAL_ANGLE - TARGET_ANGLE)

final_error = abs(final_actual_angle - TARGET_ANGLE)

print("\n" + "=" * 65)
print("VALIDATION")
print("=" * 65)

if final_error < initial_error:

    print("ATTITUDE ERROR REDUCTION: PASS")

else:

    print("ATTITUDE ERROR REDUCTION: FAIL")


if abs(final_actual_omega) < 0.02:

    print("ANGULAR VELOCITY STABILIZATION: PASS")

else:

    print("ANGULAR VELOCITY STABILIZATION: CHECK")


if maximum_torque <= 40.0 + 1e-9:

    print("RCS TORQUE LIMIT: PASS")

else:

    print("RCS TORQUE LIMIT: FAIL")


print("\nPHASE 9.6 SIMULATION COMPLETED")