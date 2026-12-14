"""
PHASE 8.9 - INTEGRATED SENSOR AND STATE-ESTIMATION VALIDATION

Run from the project root:
    python -m experiments.17_phase_8_9_validation

This experiment reuses the existing spacecraft physics engine. It does not
duplicate the translational, rotational, propulsion, or RCS physics.

Scenarios:
    1. Noiseless free fall
    2. Noisy free fall
    3. Biased-sensor free fall
    4. Powered descent
    5. Rotational motion

The physics engine owns the actual state. The sensor suite creates readings
from that state. The estimator receives sensor readings and acceleration
inputs, while telemetry compares estimated and actual states for validation.
"""

import math
from pathlib import Path
import sys

import matplotlib.pyplot as plt

# Ensure the project root is importable when this file is run directly.
PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.integrator import simulation_step

from sensors.altimeter import Altimeter
from sensors.velocity_sensor import VelocitySensor
from sensors.accelerometer import Accelerometer
from sensors.gyroscope import Gyroscope
from sensors.sensor_suite import SensorSuite

from estimation.sensor_estimator import SensorEstimator
from estimation.estimated_state import EstimatedState
from estimation.telemetry import TelemetryLogger


# ============================================================
# EXPERIMENT SETTINGS
# ============================================================

SIMULATION_DURATION = 10.0
INITIAL_ALTITUDE = 100.0
RANDOM_SEED = 42

# Sensor standard deviations (SI units).
NOISY_SENSOR_STD = {
    "altimeter": 0.25,       # m
    "velocity": 0.10,        # m/s
    "accelerometer": 0.04,   # m/s^2
    "gyroscope": 0.005,      # rad/s
}

# Constant biases for the biased-sensor experiment.
SENSOR_BIASES = {
    "altimeter": 0.20,       # m
    "velocity": 0.05,        # m/s
    "accelerometer_x": 0.02, # m/s^2
    "accelerometer_y": -0.03,# m/s^2
    "gyroscope": 0.002,      # rad/s
}


# ============================================================
# SENSOR AND ESTIMATOR FACTORY
# ============================================================

def build_sensor_estimator(
    initial_state,
    noise_enabled=False,
    bias_enabled=False
):
    """Build the project's existing sensors and combined estimator."""

    if noise_enabled:
        altimeter_std = NOISY_SENSOR_STD["altimeter"]
        velocity_std = NOISY_SENSOR_STD["velocity"]
        accelerometer_std = NOISY_SENSOR_STD["accelerometer"]
        gyroscope_std = NOISY_SENSOR_STD["gyroscope"]
    else:
        altimeter_std = 0.0
        velocity_std = 0.0
        accelerometer_std = 0.0
        gyroscope_std = 0.0

    if bias_enabled:
        altimeter_bias = SENSOR_BIASES["altimeter"]
        velocity_bias = SENSOR_BIASES["velocity"]
        accel_bias_x = SENSOR_BIASES["accelerometer_x"]
        accel_bias_y = SENSOR_BIASES["accelerometer_y"]
        gyro_bias = SENSOR_BIASES["gyroscope"]
    else:
        altimeter_bias = 0.0
        velocity_bias = 0.0
        accel_bias_x = 0.0
        accel_bias_y = 0.0
        gyro_bias = 0.0

    # Use separate deterministic seeds for reproducible sensor streams.
    sensor_suite = SensorSuite(
        altimeter=Altimeter(
            noise_std=altimeter_std,
            seed=RANDOM_SEED
        ),
        velocity_sensor=VelocitySensor(
            noise_std=velocity_std,
            seed=RANDOM_SEED + 1
        ),
        accelerometer=Accelerometer(
            noise_std=accelerometer_std,
            bias_x=accel_bias_x,
            bias_y=accel_bias_y,
            seed=RANDOM_SEED + 2
        ),
        gyroscope=Gyroscope(
            noise_std=gyroscope_std,
            bias=gyro_bias,
            seed=RANDOM_SEED + 3
        )
    )

    return SensorEstimator(
    sensor_suite=sensor_suite,
    initial_state=initial_state
)


# ============================================================
# CONTROL PROFILES
# ============================================================

def free_fall_control(time, state):
    """Engine and RCS are off."""
    return 0.0, 0.0, {}


def powered_descent_control(time, state):
    """
    A simple fixed-throttle descent demonstration.
    This is an open-loop test profile, not a landing controller.
    """
    throttle = 0.35
    gimbal = 0.0
    return throttle, gimbal, {}


def rotational_control(time, state):
    """Apply a short gimbal pulse, then return the engine to centre."""
    if 1.0 <= time < 2.0:
        gimbal = math.radians(3.0)
        throttle = 0.60
    elif 2.0 <= time < 3.0:
        gimbal = math.radians(-3.0)
        throttle = 0.60
    else:
        gimbal = 0.0
        throttle = 0.0

    return throttle, gimbal, {}


# ============================================================
# ONE COMPLETE VALIDATION RUN
# ============================================================

def run_experiment(
    name,
    control_function,
    noise_enabled=False,
    bias_enabled=False,
    duration=SIMULATION_DURATION
):
    print("\n" + "=" * 68)
    print(f"SCENARIO: {name}")
    print("=" * 68)

    config = SpacecraftConfig()

    actual_state = SpacecraftState(
        x=0.0,
        y=INITIAL_ALTITUDE,
        vx=0.0,
        vy=0.0,
        theta=0.0,
        omega=0.0,
        fuel=config.initial_fuel,
        time=0.0
    )

        # Create an independent initial estimated state.
    initial_estimate = EstimatedState(
        x=actual_state.x,
        y=actual_state.y,
        vx=actual_state.vx,
        vy=actual_state.vy,
        theta=actual_state.theta,
        omega=actual_state.omega,
        time=actual_state.time
    )

    # Initialize the estimator with the initial estimate.
    sensor_estimator = build_sensor_estimator(
        initial_state=initial_estimate,
        noise_enabled=noise_enabled,
        bias_enabled=bias_enabled
    )

    telemetry = TelemetryLogger()

    steps = int(round(duration / config.dt))

    for _ in range(steps):
        old_vx = actual_state.vx
        old_vy = actual_state.vy

        throttle, gimbal_angle, active_thrusters = control_function(
            actual_state.time,
            actual_state
        )

        diagnostics = simulation_step(
            state=actual_state,
            config=config,
            throttle=throttle,
            gimbal_angle=gimbal_angle,
            active_thrusters=active_thrusters
        )

        # Average translational acceleration over this physics timestep.
        # This avoids duplicating the force model and naturally includes
        # the burn/coast portions handled by simulation_step().
        ax = (actual_state.vx - old_vx) / config.dt
        ay = (actual_state.vy - old_vy) / config.dt

        angular_acceleration = diagnostics[
            "rotation_diagnostics"
        ]["angular_acceleration"]

        result = sensor_estimator.update(
            spacecraft_state=actual_state,
            ax=ax,
            ay=ay,
            dt=config.dt,
            gravity=config.lunar_gravity,
            ground_y=config.ground_height
        )

        telemetry.log(
            actual_state=actual_state,
            sensor_readings=result.sensor_readings,
            estimated_state=result.estimated_state
        )

        # Stop if the reference point has reached the ground.
        # The landing/contact model is validated separately in Phase 7.
        if actual_state.y <= config.ground_height:
            print("Simulation stopped: spacecraft reference point reached ground.")
            break

    print(f"Samples recorded : {len(telemetry)}")
    print(f"Final time       : {actual_state.time:.3f} s")
    print(f"Final altitude   : {actual_state.y:.3f} m")
    print(f"Final vertical v : {actual_state.vy:.3f} m/s")
    print(f"Final horizontal : {actual_state.x:.3f} m")
    print(f"Final angle      : {math.degrees(actual_state.theta):.3f} deg")
    print(f"Final angular v  : {actual_state.omega:.5f} rad/s")
    print(f"Fuel remaining   : {actual_state.fuel:.3f} kg")

    print("\nESTIMATION RMSE")
    print("-" * 40)
    for variable in TelemetryLogger.STATE_VARIABLES:
        print(f"{variable:>8}: {telemetry.calculate_rmse(variable):.6f}")

    return telemetry


# ============================================================
# PLOTTING
# ============================================================

def plot_telemetry(telemetry, title):

    records = telemetry.get_records()

    if not records:
        print(f"No records available for plot: {title}")
        return

    times = [record.time for record in records]

    actual = {
        variable: [record.actual_state[variable] for record in records]
        for variable in TelemetryLogger.STATE_VARIABLES
    }

    estimated = {
        variable: [record.estimated_state[variable] for record in records]
        for variable in TelemetryLogger.STATE_VARIABLES
    }

    plot_specs = [
        ("y", "Altitude (m)"),
        ("vy", "Vertical velocity (m/s)"),
        ("x", "Horizontal position (m)"),
        ("vx", "Horizontal velocity (m/s)"),
        ("theta", "Orientation (rad)"),
        ("omega", "Angular velocity (rad/s)")
    ]

    # Six state-variable plots in one figure.
    fig, axes = plt.subplots(
        3, 2,
        figsize=(14, 12)
    )

    for ax, (variable, ylabel) in zip(
        axes.flat, plot_specs
    ):

        ax.plot(
            times,
            actual[variable],
            label="Actual"
        )

        ax.plot(
            times,
            estimated[variable],
            "--",
            label="Estimated"
        )

        ax.set_xlabel("Time (s)")
        ax.set_ylabel(ylabel)
        ax.set_title(ylabel)
        ax.grid(True)
        ax.legend()

    fig.suptitle(title)
    fig.tight_layout()

    # Separate trajectory figure.
    trajectory_fig, trajectory_ax = plt.subplots(
        figsize=(8, 6)
    )

    trajectory_ax.plot(
        actual["x"],
        actual["y"],
        label="Actual trajectory"
    )

    trajectory_ax.plot(
        estimated["x"],
        estimated["y"],
        "--",
        label="Estimated trajectory"
    )

    trajectory_ax.set_xlabel("Horizontal position (m)")
    trajectory_ax.set_ylabel("Altitude (m)")
    trajectory_ax.set_title(f"{title} - 2D trajectory")
    trajectory_ax.grid(True)
    trajectory_ax.legend()

    trajectory_fig.tight_layout()

# ============================================================
# MAIN
# ============================================================

def main():
    results = {}

    # 1. Ideal baseline: no random noise and no sensor bias.
    results["Noiseless free fall"] = run_experiment(
        name="NOISELESS FREE FALL",
        control_function=free_fall_control
    )

    # 2. Realistic random sensor noise.
    results["Gaussian-noise free fall"] = run_experiment(
        name="GAUSSIAN SENSOR NOISE - FREE FALL",
        control_function=free_fall_control,
        noise_enabled=True
    )

    # 3. Constant sensor bias, without random noise.
    results["Biased-sensor free fall"] = run_experiment(
        name="SENSOR BIAS - FREE FALL",
        control_function=free_fall_control,
        bias_enabled=True
    )

    # 4. Powered descent using the existing propulsion model.
    results["Powered descent"] = run_experiment(
        name="POWERED DESCENT",
        control_function=powered_descent_control,
        noise_enabled=True
    )

    # 5. Rotational response to gimballed engine thrust.
    results["Rotational motion"] = run_experiment(
        name="ROTATIONAL MOTION",
        control_function=rotational_control,
        noise_enabled=True
    )

    # Plot the baseline and the two dynamic scenarios.
    plot_telemetry(
        results["Noiseless free fall"],
        "Noiseless free fall"
    )
    plot_telemetry(
        results["Powered descent"],
        "Powered descent"
    )
    plot_telemetry(
        results["Rotational motion"],
        "Rotational motion"
    )

    print("\n" + "=" * 68)
    print("PHASE 8.9 VALIDATION RUNS COMPLETED")
    print("=" * 68)
    print("Review the RMSE values and actual-vs-estimated plots.")
    print("A non-zero error is expected when noise or bias is enabled.")

    plt.show()


if __name__ == "__main__":
    main()
