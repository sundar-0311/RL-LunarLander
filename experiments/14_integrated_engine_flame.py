# ============================================================
# PHASE 6.7 - STEP 4
# INTEGRATED ENGINE FLAME VISUALIZATION
# ============================================================

import sys
import math
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation

from matplotlib.patches import Polygon

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState
from physics.rcs import body_to_world
from physics.integrator import simulation_step


# ============================================================
# 1. CONFIGURATION
# ============================================================

config = SpacecraftConfig()

simulation_duration = 8.0

center_x = 0.0
center_y = 0.0

# Engine commands
ACTIVE_THROTTLE = 0.7
GIMBAL_DEGREES = 3.0

ENGINE_SHUTDOWN_TIME = 5.0

max_gimbal = config.max_gimbal_angle


# ============================================================
# 2. INITIAL SPACECRAFT STATE
# ============================================================

state = SpacecraftState(
    x=0.0,
    y=100.0,
    vx=0.0,
    vy=0.0,
    theta=0.0,
    omega=0.0,
    fuel=config.initial_fuel,
    time=0.0
)


# ============================================================
# 3. SPACECRAFT GEOMETRY
# ============================================================

width = config.width
height = config.height

body_points = np.array([
    [-width / 2, -height / 2],
    [ width / 2, -height / 2],
    [ width / 2,  height / 2],
    [-width / 2,  height / 2]
])

left_leg_points = np.array([
    [-0.7, -2.0],
    [-1.5, -3.0]
])

right_leg_points = np.array([
    [0.7, -2.0],
    [1.5, -3.0]
])

left_foot_points = np.array([
    [-1.7, -3.0],
    [-1.2, -3.0]
])

right_foot_points = np.array([
    [1.2, -3.0],
    [1.7, -3.0]
])


# ============================================================
# 4. ENGINE GEOMETRY
# ============================================================

engine_mount = np.array([
    config.engine_mount_x,
    config.engine_mount_y
])

nozzle_length = 0.8

max_flame_length = 3.0


# ============================================================
# 5. BODY-TO-WORLD TRANSFORMATION
# ============================================================

def transform_body(points, theta, x, y):

    transformed_points = []

    for point in points:

        xb, yb = point

        xw, yw = body_to_world(
            xb,
            yb,
            theta
        )

        xw += x
        yw += y

        transformed_points.append([xw, yw])

    return np.array(transformed_points)


# ============================================================
# 6. RUN THE ACTUAL PHYSICS SIMULATION
# ============================================================

history = []

# Store initial state

history.append({
    "x": state.x,
    "y": state.y,
    "vx": state.vx,
    "vy": state.vy,
    "theta": state.theta,
    "omega": state.omega,
    "fuel": state.fuel,
    "mass": state.get_mass(config),
    "time": state.time,
    "thrust": 0.0,
    "burn_time": 0.0,
    "gimbal_angle": 0.0
})


while state.time < simulation_duration - 1e-12:

    # ----------------------------------------
    # ENGINE CONTROL
    # ----------------------------------------

    if state.time < ENGINE_SHUTDOWN_TIME:

        throttle = ACTIVE_THROTTLE

        gimbal_angle = math.radians(
            GIMBAL_DEGREES
        )

    else:

        throttle = 0.0

        gimbal_angle = 0.0

    # ----------------------------------------
    # PHYSICS INTEGRATION
    # ----------------------------------------

    diagnostics = simulation_step(
        state=state,
        config=config,
        throttle=throttle,
        gimbal_angle=gimbal_angle,
        active_thrusters={}
    )

    # ----------------------------------------
    # STORE UPDATED STATE
    # ----------------------------------------

    history.append({

        "x": state.x,
        "y": state.y,

        "vx": state.vx,
        "vy": state.vy,

        "theta": state.theta,
        "omega": state.omega,

        "fuel": state.fuel,
        "mass": state.get_mass(config),

        "time": state.time,

        "thrust": diagnostics["thrust"],

        "burn_time": diagnostics["burn_time"],

        "gimbal_angle": diagnostics["gimbal_angle"]

    })


# ============================================================
# 7. SIMULATION SUMMARY
# ============================================================

print("\n======================================")
print("INTEGRATED ENGINE SIMULATION")
print("======================================")

print(f"Simulation duration: {state.time:.2f} s")

print(f"Final position: ({state.x:.3f}, {state.y:.3f}) m")

print(f"Final velocity: ({state.vx:.3f}, {state.vy:.3f}) m/s")

print(f"Final orientation: {math.degrees(state.theta):.3f} degrees")

print(f"Final angular velocity: {state.omega:.4f} rad/s")

print(f"Remaining fuel: {state.fuel:.3f} kg")

print(f"Final mass: {state.get_mass(config):.3f} kg")

print("======================================\n")


# ============================================================
# 8. CREATE ANIMATION ENVIRONMENT
# ============================================================

fig, ax = plt.subplots(figsize=(9, 9))

ax.set_aspect("equal")

ax.set_xlabel("X Position (m)")
ax.set_ylabel("Y Position (m)")

ax.set_title(
    "Phase 6.7 - Integrated Lunar Lander Engine"
)

ax.grid(True, alpha=0.3)


# ============================================================
# 9. DRAW SPACECRAFT
# ============================================================

initial = history[0]

initial_body = transform_body(
    body_points,
    initial["theta"],
    initial["x"],
    initial["y"]
)

spacecraft = Polygon(
    initial_body,
    closed=True,
    facecolor="gray",
    edgecolor="black",
    linewidth=2
)

ax.add_patch(spacecraft)


# ============================================================
# 10. LANDING LEGS
# ============================================================

left_leg, = ax.plot([], [], "k-", linewidth=3)

right_leg, = ax.plot([], [], "k-", linewidth=3)

left_foot, = ax.plot([], [], "k-", linewidth=4)

right_foot, = ax.plot([], [], "k-", linewidth=4)


# ============================================================
# 11. ENGINE NOZZLE
# ============================================================

engine_nozzle, = ax.plot(
    [],
    [],
    color="black",
    linewidth=5
)


# ============================================================
# 12. ENGINE FLAME
# ============================================================

flame, = ax.plot(
    [],
    [],
    color="orange",
    linewidth=4
)


# ============================================================
# 13. TRAJECTORY
# ============================================================

trajectory, = ax.plot(
    [],
    [],
    "b--",
    linewidth=1.2,
    label="Trajectory"
)


# ============================================================
# 14. TELEMETRY
# ============================================================

info = ax.text(
    0.02,
    0.97,
    "",
    transform=ax.transAxes,
    verticalalignment="top",
    fontsize=9,
    bbox=dict(
        facecolor="white",
        alpha=0.85
    )
)

ax.legend(loc="upper right")


# ============================================================
# 15. ANIMATION UPDATE
# ============================================================

def update(frame):

    data = history[frame]

    x = data["x"]
    y = data["y"]

    theta = data["theta"]

    thrust = data["thrust"]

    gimbal_angle = data["gimbal_angle"]

    # ----------------------------------------
    # BODY
    # ----------------------------------------

    rotated_body = transform_body(
        body_points,
        theta,
        x,
        y
    )

    spacecraft.set_xy(rotated_body)

    # ----------------------------------------
    # LANDING LEGS
    # ----------------------------------------

    left = transform_body(
        left_leg_points,
        theta,
        x,
        y
    )

    right = transform_body(
        right_leg_points,
        theta,
        x,
        y
    )

    left_pad = transform_body(
        left_foot_points,
        theta,
        x,
        y
    )

    right_pad = transform_body(
        right_foot_points,
        theta,
        x,
        y
    )

    left_leg.set_data(left[:, 0], left[:, 1])

    right_leg.set_data(right[:, 0], right[:, 1])

    left_foot.set_data(left_pad[:, 0], left_pad[:, 1])

    right_foot.set_data(right_pad[:, 0], right_pad[:, 1])

    # ----------------------------------------
    # ENGINE NOZZLE
    # ----------------------------------------

    exhaust_body = np.array([
        -math.sin(gimbal_angle),
        -math.cos(gimbal_angle)
    ])

    nozzle_end_body = (
        engine_mount
        + exhaust_body * nozzle_length
    )

    nozzle_body_points = np.array([
        engine_mount,
        nozzle_end_body
    ])

    nozzle_world = transform_body(
        nozzle_body_points,
        theta,
        x,
        y
    )

    engine_nozzle.set_data(
        nozzle_world[:, 0],
        nozzle_world[:, 1]
    )

    # ----------------------------------------
    # ENGINE FLAME
    # ----------------------------------------

    absolute_thrust_angle = theta + gimbal_angle

    exhaust_x = -math.sin(
        absolute_thrust_angle
    )

    exhaust_y = -math.cos(
        absolute_thrust_angle
    )

    if thrust > 0 and data["burn_time"] > 0:

        flame_length = (
            max_flame_length
            * thrust / config.max_thrust
        )

        flame_start_x = nozzle_world[1, 0]
        flame_start_y = nozzle_world[1, 1]

        flame_end_x = (
            flame_start_x
            + exhaust_x * flame_length
        )

        flame_end_y = (
            flame_start_y
            + exhaust_y * flame_length
        )

        flame.set_data(
            [flame_start_x, flame_end_x],
            [flame_start_y, flame_end_y]
        )

    else:

        flame.set_data([], [])

    # ----------------------------------------
    # TRAJECTORY
    # ----------------------------------------

    trajectory.set_data(
        [item["x"] for item in history[:frame + 1]],
        [item["y"] for item in history[:frame + 1]]
    )

    # ----------------------------------------
    # TELEMETRY
    # ----------------------------------------

    info.set_text(

        f"Time: {data['time']:.2f} s\n"

        f"Position: ({x:.2f}, {y:.2f}) m\n"

        f"Velocity: ({data['vx']:.2f}, {data['vy']:.2f}) m/s\n"

        f"Orientation: {math.degrees(theta):.2f} deg\n"

        f"Angular velocity: {data['omega']:.3f} rad/s\n"

        f"Fuel: {data['fuel']:.2f} kg\n"

        f"Mass: {data['mass']:.2f} kg\n"

        f"Thrust: {thrust:.2f} N\n"

        f"Gimbal: {math.degrees(gimbal_angle):.2f} deg\n"

        f"Engine: {'ON' if thrust > 0 else 'OFF'}"
    )

    # Follow spacecraft with camera

    ax.set_xlim(x - 8, x + 8)

    ax.set_ylim(y - 8, y + 8)

    return (
        spacecraft,
        left_leg,
        right_leg,
        left_foot,
        right_foot,
        engine_nozzle,
        flame,
        trajectory,
        info
    )


# ============================================================
# 16. START ANIMATION
# ============================================================

ani = animation.FuncAnimation(
    fig,
    update,
    frames=len(history),
    interval=20,
    blit=False,
    repeat=False
)

plt.tight_layout()
plt.show()