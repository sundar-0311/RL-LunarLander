"""
Phase 9.10.6 — Full closed-loop spacecraft flight integration.

Run from the project root:
    python experiments/20_phase_9_10_6_full_closed_loop_flight.py

The controller uses estimated state and estimated mass only.
The actual spacecraft state is used by the sensor simulation and physics
integrator. Touchdown detection here is a provisional flight-test stop
condition; detailed landing-gear contact/crash validation belongs to Phase 10.
"""
import csv
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from control.gimbal_torque_allocator import GimbalTorqueAllocator
from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from estimation.estimated_state import EstimatedState
from estimation.sensor_estimator import SensorEstimator
from estimation.fuel_mass_estimator import FuelMassEstimator

from sensors.sensor_suite import SensorSuite
from sensors.accelerometer import Accelerometer
from sensors.gyroscope import Gyroscope

from control.altitude_controller import AltitudeController
from control.vertical_velocity_controller import VerticalVelocityController
from control.horizontal_position_controller import HorizontalPositionController
from control.horizontal_velocity_controller import HorizontalVelocityController
from control.thrust_vector_allocator import ThrustVectorAllocator
from control.desired_attitude_controller import DesiredAttitudeController
from control.integrated_guidance_controller import IntegratedGuidanceController
from control.attitude_controller import AttitudeController
from control.engine_rcs_coordinator import EngineRCSCoordinator

from physics.integrator import simulation_step
from control.horizontal_braking_guidance import HorizontalBrakingGuidance


# ---------------------------------------------------------------------
# SCENARIO
# ---------------------------------------------------------------------

config = SpacecraftConfig()
DT = config.dt
MAX_SIMULATION_TIME = 90.0

TARGET_X = 0.0
TARGET_ALTITUDE = 0.0
GROUND_Y = config.ground_height

# Initial downward velocity is deliberately modest. With the configured
# initial TWR of about 1.235, the vehicle has only about 0.38 m/s^2 of
# maximum net upward acceleration at full thrust.
INITIAL_X = 20.0
INITIAL_ALTITUDE = 100.0
INITIAL_VX = 0.0
INITIAL_VY = -2.0
INITIAL_THETA = 0.0
INITIAL_OMEGA = 0.0

# Landing feet extend 2.85 m below the spacecraft centre in this geometry.
# This is only a provisional stop plane, not a contact-force simulation.
TOUCHDOWN_CENTRE_HEIGHT = (
    GROUND_Y + abs(config.landing_foot_center_y)
)

MAX_DESCENT_SPEED = 2.5
BRAKING_MARGIN = 0.70
MAX_TILT_ANGLE = math.radians(10.0)

# Conservative control limits for the first integrated validation.
MAX_HORIZONTAL_VELOCITY = 2.0
MAX_HORIZONTAL_ACCELERATION = 0.20
MAX_HORIZONTAL_DECELERATION = 0.20
MAX_CLIMB_VELOCITY = 2.0
MAX_UPWARD_ACCELERATION = 0.30
MAX_DOWNWARD_ACCELERATION = 0.30
MAX_ANGULAR_VELOCITY = 0.20
MAX_ANGULAR_ACCELERATION = 0.10


# ---------------------------------------------------------------------
# INITIALIZE ACTUAL AND ESTIMATED STATES
# ---------------------------------------------------------------------

spacecraft = SpacecraftState(
    x=INITIAL_X,
    y=GROUND_Y + INITIAL_ALTITUDE,
    vx=INITIAL_VX,
    vy=INITIAL_VY,
    theta=INITIAL_THETA,
    omega=INITIAL_OMEGA,
)

initial_estimate = EstimatedState(
    x=spacecraft.x,
    y=spacecraft.y,
    vx=spacecraft.vx,
    vy=spacecraft.vy,
    theta=spacecraft.theta,
    omega=spacecraft.omega,
    time=spacecraft.time,
)


# ---------------------------------------------------------------------
# SENSORS AND ESTIMATORS
# ---------------------------------------------------------------------

sensor_suite = SensorSuite(
    accelerometer=Accelerometer(
        noise_std=0.0,
        bias_x=0.0,
        bias_y=0.0,
    ),
    gyroscope=Gyroscope(
        noise_std=0.0,
        bias=0.0,
    ),
)

sensor_estimator = SensorEstimator(
    sensor_suite=sensor_suite,
    initial_state=initial_estimate,
)

fuel_estimator = FuelMassEstimator(
    config=config,
    initial_fuel=config.initial_fuel,
)


# ---------------------------------------------------------------------
# GUIDANCE CONTROLLERS
# ---------------------------------------------------------------------

altitude_controller = AltitudeController(
    kp=0.10,
    ki=0.0,
    kd=0.0,
    max_climb_velocity=MAX_CLIMB_VELOCITY,
    max_descent_velocity=MAX_DESCENT_SPEED,
)

vertical_velocity_controller = VerticalVelocityController(
    kp=1.0,
    ki=0.0,
    kd=0.0,
    max_upward_acceleration=MAX_UPWARD_ACCELERATION,
    max_downward_acceleration=MAX_DOWNWARD_ACCELERATION,
)

horizontal_position_controller = HorizontalPositionController(
    kp=0.10,
    ki=0.0,
    kd=0.0,
    max_horizontal_velocity=MAX_HORIZONTAL_VELOCITY,
)

horizontal_braking_guidance = HorizontalBrakingGuidance(
    braking_acceleration=MAX_HORIZONTAL_DECELERATION,
    max_velocity=MAX_HORIZONTAL_VELOCITY
)

horizontal_velocity_controller = HorizontalVelocityController(
    kp=1.0,
    ki=0.0,
    kd=0.0,
    max_acceleration=MAX_HORIZONTAL_ACCELERATION,
    max_deceleration=MAX_HORIZONTAL_DECELERATION,
)

thrust_allocator = ThrustVectorAllocator(config)

desired_attitude_controller = DesiredAttitudeController(
    max_tilt_angle=MAX_TILT_ANGLE,
)

guidance_controller = IntegratedGuidanceController(
    altitude_controller=altitude_controller,
    vertical_velocity_controller=vertical_velocity_controller,
    horizontal_position_controller=horizontal_position_controller,
    horizontal_velocity_controller=horizontal_velocity_controller,
    thrust_vector_allocator=thrust_allocator,
    desired_attitude_controller=desired_attitude_controller,
    horizontal_braking_guidance=horizontal_braking_guidance
)

attitude_controller = AttitudeController(
    angle_kp=0.10,
    angle_ki=0.0,
    angle_kd=0.0,
    rate_kp=1.0,
    rate_ki=0.0,
    rate_kd=0.0,
    max_angular_velocity=MAX_ANGULAR_VELOCITY,
    max_angular_acceleration=MAX_ANGULAR_ACCELERATION,
)

engine_rcs_coordinator = EngineRCSCoordinator()

gimbal_torque_allocator = GimbalTorqueAllocator(
    max_gimbal_angle=config.max_gimbal_angle,
    max_rcs_torque=40.0,
    engine_arm=2.0,
) 


# ---------------------------------------------------------------------
# HELPERS
# ---------------------------------------------------------------------

def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def calculate_braking_descent_speed(altitude, estimated_mass):
    """
    Estimate a conservative maximum descent speed from the maximum
    available upward net acceleration.

    a_up,max = T_max / m - g
    v_safe = sqrt(2 * (margin * a_up,max) * height)

    If the vehicle cannot accelerate upward at its current mass,
    the safe braking speed returned is zero.
    """
    height = max(0.0, altitude - TOUCHDOWN_CENTRE_HEIGHT)
    max_net_upward_acceleration = (
        config.max_thrust / estimated_mass - config.lunar_gravity
    )

    usable_braking_acceleration = max(
        0.0,
        BRAKING_MARGIN * max_net_upward_acceleration,
    )

    if height <= 0.0 or usable_braking_acceleration <= 0.0:
        return 0.0

    return min(
        MAX_DESCENT_SPEED,
        math.sqrt(2.0 * usable_braking_acceleration * height),
    )


def calculate_average_engine_thrust(thrust, throttle, estimated_fuel):
    """
    Predict the fraction of this timestep for which fuel is available.
    This is used only for average engine-torque compensation. The physics
    integrator remains authoritative for actual fuel burn and thrust.
    """
    if throttle <= 0.0 or config.fuel_consumption_rate <= 0.0:
        return thrust

    predicted_burn_time = estimated_fuel / (
        config.fuel_consumption_rate * throttle
    )
    burn_fraction = clamp(predicted_burn_time / DT, 0.0, 1.0)
    return thrust * burn_fraction


# ---------------------------------------------------------------------
# TELEMETRY
# ---------------------------------------------------------------------

telemetry = []
rcs_firing_steps = 0
maximum_rcs_torque = 0.0
maximum_gimbal_command = 0.0
maximum_throttle = 0.0
touchdown_detected = False
touchdown_time = None
touchdown_status = "NOT_REACHED"


# ---------------------------------------------------------------------
# SIMULATION
# ---------------------------------------------------------------------

total_steps = int(MAX_SIMULATION_TIME / DT)

print("=" * 76)
print("PHASE 9.10.6 — FULL CLOSED-LOOP FLIGHT INTEGRATION")
print("=" * 76)
print(f"Initial position       : x={INITIAL_X:.2f} m, altitude={INITIAL_ALTITUDE:.2f} m")
print(f"Initial velocity       : vx={INITIAL_VX:.2f} m/s, vy={INITIAL_VY:.2f} m/s")
print(f"Target landing point   : x={TARGET_X:.2f} m")
print(f"Initial mass           : {config.dry_mass + config.initial_fuel:.2f} kg")
print(f"Maximum thrust         : {config.max_thrust:.2f} N")
print(f"Lunar gravity          : {config.lunar_gravity:.2f} m/s^2")
print(f"Timestep               : {DT:.3f} s")
print("=" * 76)

for step in range(total_steps):

    # The flight-control system reads only estimated state and estimated mass.
    estimated_state = sensor_estimator.estimated_state
    estimated_mass = fuel_estimator.estimated_mass
    estimated_fuel = fuel_estimator.estimated_fuel

    estimated_altitude = max(
        0.0,
        estimated_state.y - GROUND_Y,
    )

    # Dynamic descent-speed limit: the lower the altitude, the lower the
    # allowed descent speed. Modify the existing PID output bound before
    # its single update this timestep.
    safe_descent_speed = calculate_braking_descent_speed(
        altitude=estimated_state.y,
        estimated_mass=estimated_mass,
    )
    altitude_controller.pid.output_limits = (
        -safe_descent_speed,
        MAX_CLIMB_VELOCITY,
    )

    # 1. Integrated horizontal and vertical guidance.
    guidance_result = guidance_controller.update(
        target_x=TARGET_X,
        target_altitude=TARGET_ALTITUDE,
        estimated_state=estimated_state,
        estimated_mass=estimated_mass,
        dt=DT,
        ground_y=GROUND_Y,
    )

    allocation = guidance_result["allocation"]
    attitude_command = guidance_result["attitude"]

    # 2. Attitude controller tracks the body attitude target.
    desired_body_attitude = attitude_command["desired_attitude"]
    desired_angular_acceleration = attitude_controller.update(
        target_angle=desired_body_attitude,
        estimated_state=estimated_state,
        dt=DT,
    )

       # ================================================================
    # 3. TORQUE-AWARE GIMBAL ALLOCATION
    # ================================================================

    desired_thrust_angle = allocation["requested_thrust_angle"]

    requested_gimbal = wrap_angle(
        desired_thrust_angle - estimated_state.theta
    )

    required_fx = allocation["required_thrust_x"]
    required_fy = allocation["required_thrust_y"]

    # Estimate the thrust magnitude needed before final allocation.
    estimated_requested_thrust = min(
        config.max_thrust,
        math.hypot(required_fx, required_fy),
    )

    # Calculate estimated moment of inertia using the same model
    # used by EngineRCSCoordinator.
    if config.moment_of_inertia is not None:
        estimated_inertia = config.moment_of_inertia
    else:
        estimated_inertia = (
            estimated_mass
            * (config.width ** 2 + config.height ** 2)
            / 12.0
        )

    # Allocate a gimbal angle that respects RCS torque authority.
    gimbal_result = gimbal_torque_allocator.allocate(
        requested_gimbal=requested_gimbal,
        thrust=estimated_requested_thrust,
        desired_angular_acceleration=desired_angular_acceleration,
        moment_of_inertia=estimated_inertia,
    )

    commanded_gimbal = gimbal_result["commanded_gimbal"]

    actual_thrust_angle = (
        estimated_state.theta + commanded_gimbal
    )

    # ================================================================
    # 4. RECOMPUTE ACHIEVABLE THRUST
    # ================================================================

    feasible_thrust = max(
        0.0,
        required_fx * math.sin(actual_thrust_angle)
        + required_fy * math.cos(actual_thrust_angle),
    )

    throttle = (
        clamp(
            feasible_thrust / config.max_thrust,
            0.0,
            1.0,
        )
        if config.max_thrust > 0.0
        else 0.0
    )

    commanded_thrust = throttle * config.max_thrust

    # Account for fuel potentially running out during this timestep.
    average_engine_thrust = calculate_average_engine_thrust(
        thrust=commanded_thrust,
        throttle=throttle,
        estimated_fuel=estimated_fuel,
    )

    # ================================================================
    # 5. LIMIT ANGULAR ACCELERATION TO AVAILABLE RCS AUTHORITY
    # ================================================================

    # Recalculate engine torque using the estimated average thrust.
    actual_engine_torque_estimate = (
        -2.0
        * average_engine_thrust
        * math.sin(commanded_gimbal)
    )

    # RCS must satisfy:
    #
    # desired_total_torque = engine_torque + RCS_torque
    #
    # RCS torque is restricted to [-40, +40] N.m.

    minimum_feasible_alpha = (
        actual_engine_torque_estimate - 40.0
    ) / estimated_inertia

    maximum_feasible_alpha = (
        actual_engine_torque_estimate + 40.0
    ) / estimated_inertia

    feasible_angular_acceleration = clamp(
        desired_angular_acceleration,
        minimum_feasible_alpha,
        maximum_feasible_alpha,
    )

    angular_acceleration_limited = (
        abs(
            feasible_angular_acceleration
            - desired_angular_acceleration
        ) > 1e-9
    )

    # ================================================================
    # 6. UNIFIED ENGINE/RCS COORDINATION
    # ================================================================

    coordinator_result = engine_rcs_coordinator.update(
        thrust=average_engine_thrust,
        gimbal_angle=commanded_gimbal,
        estimated_state=estimated_state,
        estimated_mass=estimated_mass,
        config=config,
        desired_angular_acceleration=feasible_angular_acceleration,
    )

    active_thrusters = coordinator_result["active_thrusters"]

    # 6. Save pre-step velocity, then advance the real physics engine.
    old_vx = spacecraft.vx
    old_vy = spacecraft.vy

    physics_result = simulation_step(
        state=spacecraft,
        config=config,
        throttle=throttle,
        gimbal_angle=commanded_gimbal,
        active_thrusters=active_thrusters,
    )

    # Average world-frame acceleration over the completed physics step.
    actual_ax = (spacecraft.vx - old_vx) / DT
    actual_ay = (spacecraft.vy - old_vy) / DT

    # 7. Update model-based fuel estimate from the commanded throttle.
    fuel_estimator.update(
        throttle=throttle,
        dt=DT,
    )

    # 8. Simulated sensors measure the actual vehicle; the estimator
    #    produces the state that the controller will use next timestep.
    sensor_result = sensor_estimator.update(
        spacecraft_state=spacecraft,
        ax=actual_ax,
        ay=actual_ay,
        dt=DT,
        gravity=config.lunar_gravity,
        ground_y=GROUND_Y,
    )
    estimated_state = sensor_result.estimated_state

    # 9. Record diagnostics.
    rcs_torque = coordinator_result["actual_rcs_torque"]
    if any(active_thrusters.values()):
        rcs_firing_steps += 1

    maximum_rcs_torque = max(maximum_rcs_torque, abs(rcs_torque))
    maximum_gimbal_command = max(maximum_gimbal_command, abs(commanded_gimbal))
    maximum_throttle = max(maximum_throttle, throttle)

    record = {
        "time": spacecraft.time,
        "actual_x": spacecraft.x,
        "actual_y": spacecraft.y,
        "actual_vx": spacecraft.vx,
        "actual_vy": spacecraft.vy,
        "actual_theta": spacecraft.theta,
        "actual_omega": spacecraft.omega,
        "estimated_x": estimated_state.x,
        "estimated_y": estimated_state.y,
        "estimated_vx": estimated_state.vx,
        "estimated_vy": estimated_state.vy,
        "estimated_theta": estimated_state.theta,
        "estimated_omega": estimated_state.omega,
        "estimated_mass": estimated_mass,
        "estimated_fuel": fuel_estimator.estimated_fuel,
        "actual_fuel": spacecraft.fuel,
        "throttle": throttle,
        "thrust": commanded_thrust,
        "gimbal_angle": commanded_gimbal,
        "desired_body_attitude": desired_body_attitude,
        "desired_angular_acceleration": desired_angular_acceleration,
        "engine_torque": physics_result["engine_torque"],
        "rcs_torque": physics_result["rcs_torque"],
        "net_average_torque": physics_result["average_torque"],
        "rcs_saturated": coordinator_result["rcs_saturated"],
        "gimbal_saturated": abs(requested_gimbal - commanded_gimbal) > 1e-9,
        "thrust_saturated": feasible_thrust > config.max_thrust + 1e-9,
        "safe_descent_speed": safe_descent_speed,
        "desired_vertical_velocity": guidance_result["guidance"]["desired_vertical_velocity"],
        "desired_vertical_acceleration": guidance_result["guidance"]["desired_vertical_acceleration"],
        "desired_horizontal_velocity": guidance_result["guidance"]["desired_horizontal_velocity"],
        "desired_horizontal_acceleration": guidance_result["guidance"]["desired_horizontal_acceleration"],
        "active_thrusters": dict(active_thrusters),
        "requested_gimbal": requested_gimbal,
        "allocated_gimbal": commanded_gimbal,
        "gimbal_allocation_feasible": gimbal_result["feasible"],
        "required_rcs_torque_estimate": gimbal_result["required_rcs_torque"],
        "requested_angular_acceleration": desired_angular_acceleration,
        "feasible_angular_acceleration": feasible_angular_acceleration,
        "angular_acceleration_limited": angular_acceleration_limited,
        "horizontal_distance_remaining": abs(
    TARGET_X - estimated_state.x
),

"position_controller_velocity": (
    guidance_result["guidance"]["position_controller_velocity"]
),

"safe_horizontal_velocity": (
    guidance_result["guidance"]["safe_horizontal_velocity"]
),
    }
    telemetry.append(record)

    # Provisional touchdown plane: centre of mass reaches the landing-foot
    # centre height. Detailed leg contact and crash physics are Phase 10.
    if spacecraft.y <= TOUCHDOWN_CENTRE_HEIGHT:
        touchdown_detected = True
        touchdown_time = spacecraft.time

        vertical_speed = abs(spacecraft.vy)
        horizontal_speed = abs(spacecraft.vx)
        attitude_error = abs(wrap_angle(spacecraft.theta))

        if (
            vertical_speed <= 2.0
            and horizontal_speed <= 1.0
            and attitude_error <= math.radians(10.0)
        ):
            touchdown_status = "PROVISIONAL_SAFE_TOUCHDOWN"
        else:
            touchdown_status = "PROVISIONAL_HARD_OR_UNSTABLE_TOUCHDOWN"
        break

    # Stop if the simulation becomes numerically invalid or the vehicle
    # falls substantially below the ground reference.
    if not all(
        math.isfinite(value)
        for value in (
            spacecraft.x, spacecraft.y, spacecraft.vx,
            spacecraft.vy, spacecraft.theta, spacecraft.omega,
        )
    ):
        raise RuntimeError("Non-finite spacecraft state detected.")

    if spacecraft.y < GROUND_Y - 5.0:
        touchdown_status = "GROUND_PENETRATION"
        break

    # ---------------------------------------------------------------------
# EXPORT TELEMETRY
# ---------------------------------------------------------------------

telemetry_path = PROJECT_ROOT / "experiments" / "phase_9_10_6_telemetry.csv"

if telemetry:
    with open(telemetry_path, "w", newline="") as file:
        writer = csv.DictWriter(
            file,
            fieldnames=[
                key for key in telemetry[0]
                if key != "active_thrusters"
            ],
        )

        writer.writeheader()

        for row in telemetry:
            clean_row = {
                key: value
                for key, value in row.items()
                if key != "active_thrusters"
            }
            writer.writerow(clean_row)

    print(f"\nTelemetry exported to: {telemetry_path}")

# ---------------------------------------------------------------------
# RESULTS AND VALIDATION
# ---------------------------------------------------------------------

final_estimate = sensor_estimator.estimated_state
final_horizontal_error = abs(spacecraft.x - TARGET_X)
final_altitude = spacecraft.y - GROUND_Y
final_attitude_error = abs(wrap_angle(spacecraft.theta))

theta_errors = [
    wrap_angle(row["actual_theta"] - row["estimated_theta"])
    for row in telemetry
]
position_errors = [
    math.hypot(
        row["actual_x"] - row["estimated_x"],
        row["actual_y"] - row["estimated_y"],
    )
    for row in telemetry
]

theta_rmse = math.sqrt(
    sum(error * error for error in theta_errors) / len(theta_errors)
) if theta_errors else float("nan")

position_rmse = math.sqrt(
    sum(error * error for error in position_errors) / len(position_errors)
) if position_errors else float("nan")

print("\n" + "=" * 76)
print("FULL CLOSED-LOOP FLIGHT RESULTS")
print("=" * 76)
print(f"Simulation time             : {spacecraft.time:.2f} s")
print(f"Steps executed               : {len(telemetry)}")
print(f"Touchdown detected           : {touchdown_detected}")
print(f"Touchdown classification     : {touchdown_status}")
if touchdown_time is not None:
    print(f"Touchdown time               : {touchdown_time:.2f} s")
print(f"Final position               : x={spacecraft.x:.3f} m, y={spacecraft.y:.3f} m")
print(f"Final velocity               : vx={spacecraft.vx:.3f} m/s, vy={spacecraft.vy:.3f} m/s")
print(f"Final attitude                : {math.degrees(spacecraft.theta):.3f} deg")
print(f"Final angular velocity        : {spacecraft.omega:.5f} rad/s")
print(f"Horizontal target error       : {final_horizontal_error:.3f} m")
print(f"Final altitude above ground   : {final_altitude:.3f} m")
print(f"Final actual fuel             : {spacecraft.fuel:.3f} kg")
print(f"Estimated remaining fuel      : {fuel_estimator.estimated_fuel:.3f} kg")
print(f"Maximum throttle              : {maximum_throttle:.3f}")
print(f"Maximum gimbal command        : {math.degrees(maximum_gimbal_command):.3f} deg")
print(f"Maximum RCS torque            : {maximum_rcs_torque:.3f} N.m")
print(f"RCS firing steps              : {rcs_firing_steps}")
print(f"Position estimation RMSE      : {position_rmse:.6f} m")
print(f"Attitude estimation RMSE      : {math.degrees(theta_rmse):.6f} deg")

print("\nVALIDATION CHECKS")
print("-" * 76)
print(f"Finite final state            : {'PASS' if all(math.isfinite(v) for v in (spacecraft.x, spacecraft.y, spacecraft.vx, spacecraft.vy, spacecraft.theta, spacecraft.omega)) else 'FAIL'}")
print(f"Throttle within [0, 1]        : {'PASS' if all(0.0 <= row['throttle'] <= 1.0 for row in telemetry) else 'FAIL'}")
print(f"Gimbal within configured limit: {'PASS' if maximum_gimbal_command <= config.max_gimbal_angle + 1e-9 else 'FAIL'}")
print(f"RCS torque within 40 N.m      : {'PASS' if maximum_rcs_torque <= 40.0 + 1e-6 else 'FAIL'}")
print(f"Estimator produced telemetry : {'PASS' if len(telemetry) > 0 else 'FAIL'}")
print(f"Touchdown plane reached       : {'PASS' if touchdown_detected else 'NOT REACHED'}")

print("\nNOTE:")
print("Touchdown status is provisional. This experiment stops at the")
print("landing-foot centre-height plane; it does not yet apply landing-leg")
print("contact forces or replace the Phase 10 crash/landing validator.")
print("=" * 76)
