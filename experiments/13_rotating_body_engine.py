# ============================================================
# PHASE 6.7 - STEP 3
# ROTATING SPACECRAFT WITH LANDING LEGS AND ENGINE
# ============================================================

import sys
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation

from matplotlib.patches import Polygon

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from spacecraft.configuration import SpacecraftConfig
from physics.rcs import body_to_world


# ============================================================
# 1. CONFIGURATION
# ============================================================

config = SpacecraftConfig()

width = config.width
height = config.height

center_x = 0.0
center_y = 0.0

engine_mount = np.array([
    config.engine_mount_x,
    config.engine_mount_y
])

nozzle_length = 0.8
max_gimbal = config.max_gimbal_angle


# ============================================================
# 2. SPACECRAFT BODY
# ============================================================

body_points = np.array([
    [-width / 2, -height / 2],
    [ width / 2, -height / 2],
    [ width / 2,  height / 2],
    [-width / 2,  height / 2]
])


# ============================================================
# 3. LANDING GEAR
# ============================================================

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
# 4. BODY-TO-WORLD TRANSFORMATION
# ============================================================

def transform_body(points, theta):

    transformed_points = []

    for point in points:

        xb, yb = point

        xw, yw = body_to_world(
            xb,
            yb,
            theta
        )

        xw += center_x
        yw += center_y

        transformed_points.append([xw, yw])

    return np.array(transformed_points)


# ============================================================
# 5. ENGINE GEOMETRY
# ============================================================

def calculate_engine_geometry(theta, gimbal_angle):

    # Gimbal changes nozzle direction relative to body.
    # The exhaust points opposite to the thrust direction.

    exhaust_direction_body = np.array([
        -np.sin(gimbal_angle),
        -np.cos(gimbal_angle)
    ])

    nozzle_start_body = engine_mount

    nozzle_end_body = (
        engine_mount
        + exhaust_direction_body * nozzle_length
    )

    # Transform nozzle into world coordinates.

    nozzle_points_body = np.array([
        nozzle_start_body,
        nozzle_end_body
    ])

    nozzle_points_world = transform_body(
        nozzle_points_body,
        theta
    )

    return nozzle_points_world


# ============================================================
# 6. MATPLOTLIB ENVIRONMENT
# ============================================================

fig, ax = plt.subplots(figsize=(9, 9))

ax.set_xlim(-5, 5)
ax.set_ylim(-5, 5)

ax.set_aspect("equal")

ax.set_xlabel("X Position (m)")
ax.set_ylabel("Y Position (m)")

ax.set_title(
    "Phase 6.7 - Spacecraft with Gimballed Engine"
)

ax.grid(True, alpha=0.3)

ax.axhline(0, color="black", linewidth=0.8)
ax.axvline(0, color="black", linewidth=0.8)


# ============================================================
# 7. DRAW SPACECRAFT
# ============================================================

initial_body = transform_body(
    body_points,
    0.0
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
# 8. LANDING LEGS
# ============================================================

left_leg, = ax.plot([], [], "k-", linewidth=3)
right_leg, = ax.plot([], [], "k-", linewidth=3)

left_foot, = ax.plot([], [], "k-", linewidth=4)
right_foot, = ax.plot([], [], "k-", linewidth=4)


# ============================================================
# 9. ENGINE NOZZLE
# ============================================================

engine_nozzle, = ax.plot(
    [],
    [],
    color="black",
    linewidth=5,
    label="Main Engine"
)


# ============================================================
# 10. CENTRE OF MASS
# ============================================================

ax.plot(
    center_x,
    center_y,
    "ro",
    markersize=6,
    label="Centre of Mass"
)


# ============================================================
# 11. TELEMETRY
# ============================================================

info = ax.text(
    0.03,
    0.95,
    "",
    transform=ax.transAxes,
    verticalalignment="top",
    fontsize=10
)

ax.legend(loc="upper right")


# ============================================================
# 12. ANIMATION
# ============================================================

def update(frame):

    # Spacecraft rotation

    theta_degrees = frame

    theta = np.radians(theta_degrees)

    # Gimbal oscillates within configured limits.

    gimbal_angle = max_gimbal * np.sin(
        np.radians(frame * 2)
    )

    gimbal_degrees = np.degrees(gimbal_angle)

    # ----------------------------------------
    # BODY
    # ----------------------------------------

    rotated_body = transform_body(
        body_points,
        theta
    )

    spacecraft.set_xy(rotated_body)

    # ----------------------------------------
    # LANDING GEAR
    # ----------------------------------------

    rotated_left = transform_body(
        left_leg_points,
        theta
    )

    rotated_right = transform_body(
        right_leg_points,
        theta
    )

    rotated_left_foot = transform_body(
        left_foot_points,
        theta
    )

    rotated_right_foot = transform_body(
        right_foot_points,
        theta
    )

    left_leg.set_data(
        rotated_left[:, 0],
        rotated_left[:, 1]
    )

    right_leg.set_data(
        rotated_right[:, 0],
        rotated_right[:, 1]
    )

    left_foot.set_data(
        rotated_left_foot[:, 0],
        rotated_left_foot[:, 1]
    )

    right_foot.set_data(
        rotated_right_foot[:, 0],
        rotated_right_foot[:, 1]
    )

    # ----------------------------------------
    # ENGINE NOZZLE
    # ----------------------------------------

    nozzle_points = calculate_engine_geometry(
        theta,
        gimbal_angle
    )

    engine_nozzle.set_data(
        nozzle_points[:, 0],
        nozzle_points[:, 1]
    )

    # ----------------------------------------
    # TELEMETRY
    # ----------------------------------------

    absolute_thrust_angle = theta + gimbal_angle

    info.set_text(
        f"Spacecraft Orientation: {theta_degrees:.1f} deg\n"
        f"Gimbal Angle: {gimbal_degrees:.2f} deg\n"
        f"Absolute Thrust Angle: "
        f"{np.degrees(absolute_thrust_angle):.2f} deg\n"
        f"Engine Mount: "
        f"({engine_mount[0]:.1f}, {engine_mount[1]:.1f}) m"
    )

    return (
        spacecraft,
        left_leg,
        right_leg,
        left_foot,
        right_foot,
        engine_nozzle,
        info
    )


# ============================================================
# 13. START ANIMATION
# ============================================================

ani = animation.FuncAnimation(
    fig,
    update,
    frames=np.arange(0, 361, 2),
    interval=30,
    blit=False,
    repeat=True
)

plt.tight_layout()
plt.show()