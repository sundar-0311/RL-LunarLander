# ============================================================
# PHASE 6.7 - STEP 5
# INTEGRATED RCS THRUSTER VISUALIZATION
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

from physics.rcs import (
    body_to_world,
    RCS_THRUSTERS
)

from physics.integrator import simulation_step


# ============================================================
# 1. CONFIGURATION
# ============================================================

config = SpacecraftConfig()

simulation_duration = 8.0

max_flame_length = 0.8

# Main engine remains off.
MAIN_ENGINE_THROTTLE = 0.0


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
# 4. COORDINATE TRANSFORMATION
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

        transformed_points.append([
            xw + x,
            yw + y
        ])

    return np.array(transformed_points)


# ============================================================
# 5. RCS CONTROL SCHEDULE
# ============================================================

def get_rcs_commands(time):

    # 0 - 2 seconds:
    # Upper thruster only

    if time < 2.0:

        return {
            "upper": True,
            "lower": False
        }

    # 2 - 4 seconds:
    # Lower thruster only

    elif time < 4.0:

        return {
            "upper": False,
            "lower": True
        }

    # 4 - 6 seconds:
    # Both thrusters

    elif time < 6.0:

        return {
            "upper": True,
            "lower": True
        }

    # 6 - 8 seconds:
    # Both OFF

    else:

        return {
            "upper": False,
            "lower": False
        }


# ============================================================
# 6. RUN INTEGRATED PHYSICS SIMULATION
# ============================================================

history = []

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

    "active_thrusters": {
        "upper": False,
        "lower": False
    },

    "rcs_force_x": 0.0,
    "rcs_force_y": 0.0,
    "rcs_torque": 0.0

})


while state.time < simulation_duration - 1e-9:

    # ----------------------------------------
    # GET RCS COMMANDS
    # ----------------------------------------

    active_thrusters = get_rcs_commands(
        state.time
    )

    # ----------------------------------------
    # RUN PHYSICS
    # ----------------------------------------

    diagnostics = simulation_step(

        state=state,

        config=config,

        throttle=MAIN_ENGINE_THROTTLE,

        gimbal_angle=0.0,

        active_thrusters=active_thrusters

    )

    # ----------------------------------------
    # STORE STATE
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

        "active_thrusters": active_thrusters.copy(),

        "rcs_force_x": diagnostics["rcs_force_x"],

        "rcs_force_y": diagnostics["rcs_force_y"],

        "rcs_torque": diagnostics["rcs_torque"]

    })


# ============================================================
# 7. SIMULATION SUMMARY
# ============================================================

print("\n======================================")
print("INTEGRATED RCS SIMULATION")
print("======================================")

print(f"Simulation duration: {state.time:.2f} s")

print(f"Final X position: {state.x:.4f} m")
print(f"Final Y position: {state.y:.4f} m")

print(f"Final X velocity: {state.vx:.4f} m/s")
print(f"Final Y velocity: {state.vy:.4f} m/s")

print(f"Final orientation: {math.degrees(state.theta):.4f} degrees")

print(f"Final angular velocity: {state.omega:.5f} rad/s")

print(f"Remaining fuel: {state.fuel:.2f} kg")

print("======================================\n")


# ============================================================
# 8. CREATE ANIMATION
# ============================================================

fig, ax = plt.subplots(figsize=(9, 9))

ax.set_aspect("equal")

ax.set_xlabel("X Position (m)")
ax.set_ylabel("Y Position (m)")

ax.set_title(
    "Phase 6.7 - Integrated RCS Thrusters"
)

ax.grid(True, alpha=0.3)


# ============================================================
# 9. SPACECRAFT BODY
# ============================================================

spacecraft = Polygon(
    transform_body(
        body_points,
        0.0,
        state.x,
        state.y
    ),
    closed=True,
    facecolor="gray",
    edgecolor="black",
    linewidth=2
)

ax.add_patch(spacecraft)


# ============================================================
# 10. LANDING GEAR
# ============================================================

left_leg, = ax.plot([], [], "k-", linewidth=3)
right_leg, = ax.plot([], [], "k-", linewidth=3)

left_foot, = ax.plot([], [], "k-", linewidth=4)
right_foot, = ax.plot([], [], "k-", linewidth=4)


# ============================================================
# 11. RCS THRUSTER VISUAL ELEMENTS
# ============================================================

rcs_markers = {}

rcs_plumes = {}

for name in RCS_THRUSTERS:

    rcs_markers[name], = ax.plot(
        [],
        [],
        "ko",
        markersize=6
    )

    rcs_plumes[name], = ax.plot(
        [],
        [],
        color="orange",
        linewidth=3
    )


# ============================================================
# 12. TRAJECTORY
# ============================================================

trajectory, = ax.plot(
    [],
    [],
    "b--",
    linewidth=1.2,
    label="Trajectory"
)


# ============================================================
# 13. TELEMETRY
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
# 14. ANIMATION UPDATE
# ============================================================

def update(frame):

    data = history[frame]

    x = data["x"]
    y = data["y"]

    theta = data["theta"]

    # ----------------------------------------
    # SPACECRAFT BODY
    # ----------------------------------------

    rotated_body = transform_body(
        body_points,
        theta,
        x,
        y
    )

    spacecraft.set_xy(rotated_body)

    # ----------------------------------------
    # LANDING GEAR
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
    # RCS THRUSTER VISUALIZATION
    # ----------------------------------------

    active = data["active_thrusters"]

    for name, thruster in RCS_THRUSTERS.items():

        rx_body, ry_body = thruster["position"]

        fx_body, fy_body = thruster["force"]

        # Transform mounting position.

        mount = transform_body(
            np.array([[rx_body, ry_body]]),
            theta,
            x,
            y
        )[0]

        rcs_markers[name].set_data(
            [mount[0]],
            [mount[1]]
        )

        if active[name]:

            # Transform force direction.
            # Exhaust points opposite to force.

            fx_world, fy_world = body_to_world(
                fx_body,
                fy_body,
                theta
            )

            force_magnitude = math.hypot(
                fx_body,
                fy_body
            )

            exhaust_x = -fx_world / force_magnitude
            exhaust_y = -fy_world / force_magnitude

            flame_end_x = (
                mount[0]
                + exhaust_x * max_flame_length
            )

            flame_end_y = (
                mount[1]
                + exhaust_y * max_flame_length
            )

            rcs_plumes[name].set_data(
                [mount[0], flame_end_x],
                [mount[1], flame_end_y]
            )

        else:

            rcs_plumes[name].set_data([], [])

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

    active_names = [
        name.upper()
        for name, status in active.items()
        if status
    ]

    active_text = (
        ", ".join(active_names)
        if active_names
        else "NONE"
    )

    info.set_text(

        f"Time: {data['time']:.2f} s\n"

        f"Position: ({x:.2f}, {y:.2f}) m\n"

        f"Velocity: ({data['vx']:.3f}, {data['vy']:.3f}) m/s\n"

        f"Orientation: {math.degrees(theta):.2f} deg\n"

        f"Angular velocity: {data['omega']:.4f} rad/s\n"

        f"Active RCS: {active_text}\n"

        f"RCS Force X: {data['rcs_force_x']:.2f} N\n"

        f"RCS Force Y: {data['rcs_force_y']:.2f} N\n"

        f"RCS Torque: {data['rcs_torque']:.2f} Nm\n"

        f"Main Engine: OFF"
    )

    # Follow spacecraft

    ax.set_xlim(x - 8, x + 8)

    ax.set_ylim(y - 8, y + 8)

    return (
        spacecraft,
        left_leg,
        right_leg,
        left_foot,
        right_foot,
        *rcs_markers.values(),
        *rcs_plumes.values(),
        trajectory,
        info
    )


# ============================================================
# 15. START ANIMATION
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