# ============================================================
# PHASE 6.7 - STEP 2
# ROTATING SPACECRAFT WITH LANDING LEGS
# ============================================================

import sys
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation

from matplotlib.patches import Polygon

# Add project root to Python path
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


# ============================================================
# 2. SPACECRAFT BODY GEOMETRY
# ============================================================

body_points = np.array([
    [-width / 2, -height / 2],
    [ width / 2, -height / 2],
    [ width / 2,  height / 2],
    [-width / 2,  height / 2]
])


# ============================================================
# 3. LANDING LEG GEOMETRY
# ============================================================

# Left landing leg
left_leg_points = np.array([
    [-0.7, -2.0],
    [-1.5, -3.0]
])

# Left landing foot
left_foot_points = np.array([
    [-1.7, -3.0],
    [-1.2, -3.0]
])

# Right landing leg
right_leg_points = np.array([
    [0.7, -2.0],
    [1.5, -3.0]
])

# Right landing foot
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
# 5. MATPLOTLIB ENVIRONMENT
# ============================================================

fig, ax = plt.subplots(figsize=(8, 8))

ax.set_xlim(-5, 5)
ax.set_ylim(-5, 5)

ax.set_aspect("equal")

ax.set_xlabel("X Position (m)")
ax.set_ylabel("Y Position (m)")

ax.set_title(
    "Phase 6.7 - Rotating Spacecraft with Landing Legs"
)

ax.grid(True, alpha=0.3)

ax.axhline(0, color="black", linewidth=0.8)
ax.axvline(0, color="black", linewidth=0.8)


# ============================================================
# 6. DRAW SPACECRAFT BODY
# ============================================================

initial_body = transform_body(
    body_points,
    theta=0.0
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
# 7. DRAW LANDING LEGS
# ============================================================

left_leg, = ax.plot(
    [],
    [],
    color="black",
    linewidth=3
)

right_leg, = ax.plot(
    [],
    [],
    color="black",
    linewidth=3
)

left_foot, = ax.plot(
    [],
    [],
    color="black",
    linewidth=4
)

right_foot, = ax.plot(
    [],
    [],
    color="black",
    linewidth=4
)


# ============================================================
# 8. CENTRE OF MASS
# ============================================================

center, = ax.plot(
    center_x,
    center_y,
    "ro",
    markersize=6,
    label="Centre of Mass"
)


# ============================================================
# 9. TELEMETRY
# ============================================================

info = ax.text(
    0.03,
    0.95,
    "",
    transform=ax.transAxes,
    verticalalignment="top",
    fontsize=11
)

ax.legend(loc="upper right")


# ============================================================
# 10. ANIMATION UPDATE
# ============================================================

def update(frame):

    theta_degrees = frame

    theta = np.radians(theta_degrees)

    # ----------------------------------------
    # ROTATE BODY
    # ----------------------------------------

    rotated_body = transform_body(
        body_points,
        theta
    )

    spacecraft.set_xy(rotated_body)

    # ----------------------------------------
    # ROTATE LEFT LANDING LEG
    # ----------------------------------------

    rotated_left_leg = transform_body(
        left_leg_points,
        theta
    )

    left_leg.set_data(
        rotated_left_leg[:, 0],
        rotated_left_leg[:, 1]
    )

    # ----------------------------------------
    # ROTATE RIGHT LANDING LEG
    # ----------------------------------------

    rotated_right_leg = transform_body(
        right_leg_points,
        theta
    )

    right_leg.set_data(
        rotated_right_leg[:, 0],
        rotated_right_leg[:, 1]
    )

    # ----------------------------------------
    # ROTATE LANDING FEET
    # ----------------------------------------

    rotated_left_foot = transform_body(
        left_foot_points,
        theta
    )

    left_foot.set_data(
        rotated_left_foot[:, 0],
        rotated_left_foot[:, 1]
    )

    rotated_right_foot = transform_body(
        right_foot_points,
        theta
    )

    right_foot.set_data(
        rotated_right_foot[:, 0],
        rotated_right_foot[:, 1]
    )

    # ----------------------------------------
    # UPDATE TELEMETRY
    # ----------------------------------------

    info.set_text(
        f"Orientation: {theta_degrees:.1f} degrees\n"
        f"Orientation: {theta:.3f} radians\n"
        f"Rotation: Clockwise-positive\n"
        f"Components: Body + 2 Landing Legs"
    )

    return (
        spacecraft,
        left_leg,
        right_leg,
        left_foot,
        right_foot,
        info
    )


# ============================================================
# 11. START ANIMATION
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
