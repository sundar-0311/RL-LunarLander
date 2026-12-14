# ============================================================
# PHASE 6.7 - STEP 6
# FULL INTEGRATED SPACECRAFT VISUALIZATION
# ============================================================

import sys
import math
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation

from matplotlib.patches import Polygon, Rectangle

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

from physics.rcs import (
    body_to_world,
    RCS_THRUSTERS
)

from physics.integrator import simulation_step

from physics.landing_gear import (
    calculate_landing_gear,
    detect_ground_contact,
    resolve_multiple_contact_collision,
    correct_ground_penetration,
    evaluate_landing_stability
)


# ============================================================
# 1. CONFIGURATION
# ============================================================

config = SpacecraftConfig()

SIMULATION_DURATION = 10.0

MAX_MAIN_FLAME_LENGTH = 3.0
MAX_RCS_FLAME_LENGTH = 0.8

NOZZLE_LENGTH = 0.8

# Main engine configuration
MAIN_THROTTLE = 0.7

# Gimbal configuration
GIMBAL_POSITIVE = math.radians(3.0)
GIMBAL_NEGATIVE = math.radians(-3.0)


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
    [-0.75,  2.0],
    [ 0.75,  2.0],
    [ 1.00,  1.5],
    [ 0.80, -1.5],
    [ 0.50, -2.0],
    [-0.50, -2.0],
    [-0.80, -1.5],
    [-1.00,  1.5]
])


# ============================================================
# LANDING GEAR GEOMETRY
# ============================================================

left_leg_points = np.array([
    [-0.70, -1.50],
    [-1.45, -2.85]
])

right_leg_points = np.array([
    [0.70, -1.50],
    [1.45, -2.85]
])

left_foot_points = np.array([
    [-1.65, -2.85],
    [-1.25, -2.85]
])

right_foot_points = np.array([
    [1.25, -2.85],
    [1.65, -2.85]
])


# Main engine mount

engine_mount = np.array([
    config.engine_mount_x,
    config.engine_mount_y
])


# ============================================================
# 4. BODY-TO-WORLD TRANSFORMATION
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
            x + xw,
            y + yw
        ])

    return np.array(transformed_points)

# ============================================================
# MAIN ENGINE NOZZLE GEOMETRY
# ============================================================

def calculate_nozzle_geometry(theta, gimbal_angle, x, y):

    nozzle_length = 0.8

    nozzle_width = 0.45

    nozzle_exit_width = 0.65

    # Exhaust direction in body coordinates

    exhaust_direction = np.array([
        -math.sin(gimbal_angle),
        -math.cos(gimbal_angle)
    ])

    # Perpendicular direction

    perpendicular = np.array([
        math.cos(gimbal_angle),
        -math.sin(gimbal_angle)
    ])

    # Nozzle entrance and exit centres

    start = engine_mount

    end = (
        engine_mount
        + exhaust_direction * nozzle_length
    )

    # Construct trapezoidal nozzle

    nozzle_points = np.array([

        start + perpendicular * nozzle_width / 2,

        start - perpendicular * nozzle_width / 2,

        end - perpendicular * nozzle_exit_width / 2,

        end + perpendicular * nozzle_exit_width / 2

    ])

    # Transform nozzle into world coordinates

    return transform_body(
        nozzle_points,
        theta,
        x,
        y
    )

def calculate_flame_geometry(
    nozzle_points,
    theta,
    gimbal_angle,
    flame_length,
    flame_width=0.45
):

    # Absolute exhaust direction
    phi = theta + gimbal_angle

    exhaust = np.array([
        -math.sin(phi),
        -math.cos(phi)
    ])

    perpendicular = np.array([
        math.cos(phi),
        -math.sin(phi)
    ])

    # Nozzle exit centre
    exit_center = (
        nozzle_points[2] + nozzle_points[3]
    ) / 2

    # Flame base
    base_left = (
        exit_center
        + perpendicular * flame_width / 2
    )

    base_right = (
        exit_center
        - perpendicular * flame_width / 2
    )

    # Flame tip
    tip = (
        exit_center
        + exhaust * flame_length
    )

    return np.array([
        base_left,
        base_right,
        tip
    ])


def calculate_rcs_plume_geometry(
    mount,
    force_x_world,
    force_y_world,
    plume_length,
    plume_width=0.18
):
    """
    Return a tapered triangular RCS exhaust plume.

    The exhaust points opposite to the force applied by the thruster.
    All inputs and returned coordinates are in world coordinates.
    """

    force_magnitude = math.hypot(
        force_x_world,
        force_y_world
    )

    if force_magnitude <= 1e-12:
        return None

    # Exhaust direction is opposite to the thrust force.
    exhaust_direction = np.array([
        -force_x_world / force_magnitude,
        -force_y_world / force_magnitude
    ])

    # Unit vector perpendicular to the exhaust direction.
    perpendicular = np.array([
        -exhaust_direction[1],
        exhaust_direction[0]
    ])

    base_left = (
        mount
        + perpendicular * plume_width / 2
    )

    base_right = (
        mount
        - perpendicular * plume_width / 2
    )

    tip = mount + exhaust_direction * plume_length

    return np.array([
        base_left,
        base_right,
        tip
    ])



# ============================================================
# 5. CONTROL SCHEDULE
# ============================================================

def get_control_commands(time):

    EPSILON = 1e-9

    if time < 2.0 - EPSILON:

        return {
            "throttle": 0.7,
            "gimbal": GIMBAL_POSITIVE,
            "thrusters": {
                "upper": True,
                "lower": False
            }
        }

    elif time < 4.0 - EPSILON:

        return {
            "throttle": 0.7,
            "gimbal": GIMBAL_NEGATIVE,
            "thrusters": {
                "upper": False,
                "lower": True
            }
        }

    elif time < 6.0 - EPSILON:

        return {
            "throttle": 0.7,
            "gimbal": GIMBAL_POSITIVE,
            "thrusters": {
                "upper": True,
                "lower": True
            }
        }

    elif time < 8.0 - EPSILON:

        return {
            "throttle": 0.0,
            "gimbal": 0.0,
            "thrusters": {
                "upper": True,
                "lower": False
            }
        }

    else:

        return {
            "throttle": 0.0,
            "gimbal": 0.0,
            "thrusters": {
                "upper": False,
                "lower": False
            }
        }


# ============================================================
# 6. RUN INTEGRATED PHYSICS
# ============================================================

history = []

# Initial state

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
    "throttle": 0.0,
    "gimbal": 0.0,

    "thrusters": {
        "upper": False,
        "lower": False
    },

    "rcs_force_x": 0.0,
    "rcs_force_y": 0.0,
    "rcs_torque": 0.0,

    "engine_torque": 0.0,
    "average_torque": 0.0

})


while state.time < SIMULATION_DURATION - 1e-9:

    # ----------------------------------------
    # GET CONTROL COMMANDS
    # ----------------------------------------

    commands = get_control_commands(
        state.time
    )

    throttle = commands["throttle"]

    gimbal_angle = commands["gimbal"]

    active_thrusters = commands["thrusters"]

    # ----------------------------------------
    # EXECUTE PHYSICS STEP
    # ----------------------------------------

    diagnostics = simulation_step(

        state=state,

        config=config,

        throttle=throttle,

        gimbal_angle=gimbal_angle,

        active_thrusters=active_thrusters

    )

        # ----------------------------------------
    # LANDING GEAR AND COLLISION SYSTEM
    # ----------------------------------------

    landing_geometry = calculate_landing_gear(
        state,
        config
    )

    contact_data = detect_ground_contact(
        landing_geometry,
        config
    )

    collision_data = None
    penetration_data = None

    landing_status = "AIRBORNE"

    if contact_data["any_contact"]:

        # Resolve collision impulses
        collision_data = resolve_multiple_contact_collision(
            state=state,
            geometry=landing_geometry,
            config=config,
            restitution=0.1,
            friction_coefficient=0.6,
            max_iterations=100
        )

        # Recalculate geometry after collision
        landing_geometry = calculate_landing_gear(
            state,
            config
        )

        # Correct ground penetration
        penetration_data = correct_ground_penetration(
            state,
            config
        )

        # Recalculate geometry after positional correction
        landing_geometry = calculate_landing_gear(
            state,
            config
        )

        # Evaluate landing stability
        stability_data = evaluate_landing_stability(
            state,
            landing_geometry,
            config
        )

        landing_status = stability_data["status"]

    # ----------------------------------------
    # SAVE UPDATED STATE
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
        "throttle": throttle,

        "gimbal": diagnostics["gimbal_angle"],

        "thrusters": active_thrusters.copy(),

        "rcs_force_x": diagnostics["rcs_force_x"],
        "rcs_force_y": diagnostics["rcs_force_y"],
        "rcs_torque": diagnostics["rcs_torque"],

        "engine_torque": diagnostics["engine_torque"],
        "average_torque": diagnostics["average_torque"]

    })


# ============================================================
# 7. SIMULATION SUMMARY
# ============================================================

print("\n==========================================")
print("FULL INTEGRATED SPACECRAFT SIMULATION")
print("==========================================")

print(f"Simulation duration: {state.time:.3f} s")

print("\nFINAL POSITION")

print(f"X: {state.x:.4f} m")
print(f"Y: {state.y:.4f} m")

print("\nFINAL VELOCITY")

print(f"VX: {state.vx:.4f} m/s")
print(f"VY: {state.vy:.4f} m/s")

print("\nFINAL ROTATION")

print(f"Theta: {math.degrees(state.theta):.4f} degrees")
print(f"Omega: {state.omega:.5f} rad/s")

print("\nFINAL PROPULSION")

print(f"Fuel remaining: {state.fuel:.4f} kg")
print(f"Final mass: {state.get_mass(config):.4f} kg")

print(f"Fuel consumed: {config.initial_fuel - state.fuel:.4f} kg")

print("\n==========================================\n")


# ============================================================
# 8. CREATE VISUALIZATION ENVIRONMENT
# ============================================================

fig, ax = plt.subplots(figsize=(10, 10))

ax.set_aspect("equal")

ax.set_xlabel("Horizontal Position (m)")
ax.set_ylabel("Vertical Position (m)")

ax.set_title(
    "Phase 6.7 - Full Integrated Lunar Spacecraft"
)

ax.grid(True, alpha=0.3)

ax.axhline(
    0,
    color="black",
    linewidth=2,
    label="Lunar Surface"
)


# ============================================================
# 9. SPACECRAFT BODY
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
# 10. LANDING GEAR
# ============================================================

left_leg, = ax.plot([], [], "k-", linewidth=5)
right_leg, = ax.plot([], [], "k-", linewidth=5)

left_foot, = ax.plot([], [], "k-", linewidth=6)
right_foot, = ax.plot([], [], "k-", linewidth=6)


# ============================================================
# 11. MAIN ENGINE
# ============================================================

engine_nozzle = Polygon(
    calculate_nozzle_geometry(
        0.0,
        0.0,
        0.0,
        0.0
    ),
    closed=True,
    facecolor="black",
    edgecolor="black",
    linewidth=1.5,
    label="Main Engine"
)

ax.add_patch(engine_nozzle)

main_flame = Polygon(
    [[0, 0], [0, 0], [0, 0]],
    closed=True,
    facecolor="orange",
    edgecolor="red",
    linewidth=0.8,
    visible=False
)

ax.add_patch(main_flame)


# ============================================================
# 12. RCS THRUSTERS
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

    rcs_plumes[name] = Polygon(
        [[0, 0], [0, 0], [0, 0]],
        closed=True,
        facecolor="orange",
        edgecolor="red",
        linewidth=0.7,
        visible=False
    )

    ax.add_patch(rcs_plumes[name])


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
# 14. CENTRE OF MASS
# ============================================================

center_marker, = ax.plot(
    [],
    [],
    "ro",
    markersize=5,
    label="Centre of Mass"
)


# ============================================================
# 15. TELEMETRY
# ============================================================

info = ax.text(
    0.02,
    0.97,
    "",
    transform=ax.transAxes,
    verticalalignment="top",
    fontsize=8,
    family="monospace",
    bbox=dict(
        facecolor="white",
        edgecolor="black",
        alpha=0.90,
        boxstyle="round,pad=0.5"
    )
)

# Fuel gauge: background track and dynamically updated fill.
fuel_gauge_background = Rectangle(
    (0.02, 0.025),
    0.30,
    0.018,
    transform=ax.transAxes,
    facecolor="lightgray",
    edgecolor="black",
    linewidth=0.8,
    zorder=10
)
ax.add_patch(fuel_gauge_background)

fuel_gauge_fill = Rectangle(
    (0.02, 0.025),
    0.30,
    0.018,
    transform=ax.transAxes,
    facecolor="green",
    edgecolor="none",
    zorder=11
)
ax.add_patch(fuel_gauge_fill)

fuel_gauge_label = ax.text(
    0.02,
    0.050,
    "FUEL",
    transform=ax.transAxes,
    fontsize=8,
    verticalalignment="bottom",
    zorder=12
)

ax.legend(loc="upper right")

# ============================================================
# OVERVIEW MAP
# ============================================================

overview_ax = ax.inset_axes([0.66, 0.04, 0.31, 0.27])

overview_ax.set_title(
    "Trajectory Overview",
    fontsize=9
)

overview_ax.set_xlabel("X (m)", fontsize=8)
overview_ax.set_ylabel("Y (m)", fontsize=8)

overview_ax.tick_params(labelsize=7)

overview_ax.grid(True, alpha=0.3)

# Complete trajectory

all_x = [item["x"] for item in history]
all_y = [item["y"] for item in history]

x_min = min(all_x) - 15
x_max = max(all_x) + 15

y_min = min(0, min(all_y)) - 5
y_max = max(all_y) + 10

overview_ax.set_xlim(x_min, x_max)
overview_ax.set_ylim(y_min, y_max)

# Lunar surface

overview_ax.axhline(
    0,
    color="black",
    linewidth=2
)

# Complete trajectory

overview_ax.plot(
    all_x,
    all_y,
    "b--",
    linewidth=1
)

# Current spacecraft position

overview_marker, = overview_ax.plot(
    [],
    [],
    "ro",
    markersize=5
)

# Main camera viewing region

camera_rectangle = Rectangle(
    (0, 0),
    20,
    20,
    fill=False,
    edgecolor="red",
    linewidth=1.2
)

overview_ax.add_patch(camera_rectangle)

overview_ax.set_facecolor("white")


# ============================================================
# 16. ANIMATION UPDATE
# ============================================================

def update(frame):

    data = history[frame]

    x = data["x"]
    y = data["y"]

    theta = data["theta"]

    thrust = data["thrust"]

    gimbal_angle = data["gimbal"]

    active_thrusters = data["thrusters"]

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
    # CENTRE OF MASS
    # ----------------------------------------

    center_marker.set_data(
        [x],
        [y]
    )

    # ----------------------------------------
    # MAIN ENGINE NOZZLE
    # ----------------------------------------

    exhaust_body = np.array([
        -math.sin(gimbal_angle),
        -math.cos(gimbal_angle)
    ])

    nozzle_end_body = (
        engine_mount
        + exhaust_body * NOZZLE_LENGTH
    )

    # ----------------------------------------
# MAIN ENGINE NOZZLE
# ----------------------------------------

    nozzle_points = calculate_nozzle_geometry(
        theta,
        gimbal_angle,
        x,
        y
    )

    # ----------------------------------------
# MAIN ENGINE NOZZLE
# ----------------------------------------

    nozzle_points = calculate_nozzle_geometry(
        theta,
        gimbal_angle,
        x,
        y
    )

    engine_nozzle.set_xy(nozzle_points)

   # ----------------------------------------
    # MAIN ENGINE FLAME
    # ----------------------------------------

    if thrust > 0:

        flame_length = (
            MAX_MAIN_FLAME_LENGTH
            * thrust / config.max_thrust
        )

        flame_points = calculate_flame_geometry(
            nozzle_points,
            theta,
            gimbal_angle,
            flame_length
        )

        main_flame.set_xy(flame_points)
        main_flame.set_visible(True)

    else:

        main_flame.set_visible(False)

    # ----------------------------------------
    # RCS THRUSTERS AND PLUMES
    # ----------------------------------------

    for name, thruster in RCS_THRUSTERS.items():

        rx_body, ry_body = thruster["position"]

        fx_body, fy_body = thruster["force"]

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

        if active_thrusters[name]:

            fx_world, fy_world = body_to_world(
                fx_body,
                fy_body,
                theta
            )

            plume_points = calculate_rcs_plume_geometry(
                mount=mount,
                force_x_world=fx_world,
                force_y_world=fy_world,
                plume_length=MAX_RCS_FLAME_LENGTH
            )

            if plume_points is not None:
                rcs_plumes[name].set_xy(plume_points)
                rcs_plumes[name].set_visible(True)
            else:
                rcs_plumes[name].set_visible(False)

        else:

            rcs_plumes[name].set_visible(False)

    # ----------------------------------------
    # TRAJECTORY
    # ----------------------------------------

    trajectory.set_data(
        [item["x"] for item in history[:frame + 1]],
        [item["y"] for item in history[:frame + 1]]
    )

    # ----------------------------------------
    # ADVANCED TELEMETRY
    # ----------------------------------------

    active_names = [
        name.upper()
        for name, active in active_thrusters.items()
        if active
    ]

    active_text = ", ".join(active_names) if active_names else "NONE"

    # Rectangular-body inertia approximation, consistent with project physics.
    inertia = (
        data["mass"]
        * (config.width ** 2 + config.height ** 2)
        / 12.0
    )

    angular_acceleration = (
        data["average_torque"] / inertia
        if inertia > 0
        else 0.0
    )

    fuel_fraction = (
        max(0.0, min(1.0, data["fuel"] / config.initial_fuel))
        if config.initial_fuel > 0
        else 0.0
    )
    fuel_percent = fuel_fraction * 100.0

    upper_force = (
        math.hypot(*RCS_THRUSTERS["upper"]["force"])
        if active_thrusters.get("upper", False)
        else 0.0
    )
    lower_force = (
        math.hypot(*RCS_THRUSTERS["lower"]["force"])
        if active_thrusters.get("lower", False)
        else 0.0
    )

    throttle_percent = data["throttle"] * 100.0

    info.set_text(
        f"FLIGHT DATA\n"
        f"Time: {data['time']:.2f} s\n"
        f"Position: X {x:7.2f} m | Alt {y:7.2f} m\n"
        f"Velocity: VX {data['vx']:6.2f} | VY {data['vy']:6.2f} m/s\n"
        f"\nATTITUDE\n"
        f"Angle: {math.degrees(theta):7.2f} deg\n"
        f"Angular rate: {data['omega']:7.3f} rad/s\n"
        f"Angular accel.: {angular_acceleration:7.4f} rad/s^2\n"
        f"\nPROPULSION\n"
        f"Engine: {'ON' if thrust > 0 else 'OFF'} | Throttle: {throttle_percent:5.1f}%\n"
        f"Thrust: {thrust:7.1f} N | Gimbal: {math.degrees(gimbal_angle):5.2f} deg\n"
        f"Fuel: {data['fuel']:7.2f} kg ({fuel_percent:5.1f}%)\n"
        f"Mass: {data['mass']:7.2f} kg\n"
        f"\nREACTION CONTROL\n"
        f"Active RCS: {active_text}\n"
        f"Upper force: {upper_force:5.1f} N | Lower: {lower_force:5.1f} N\n"
        f"RCS torque: {data['rcs_torque']:7.1f} Nm\n"
        f"Engine torque: {data['engine_torque']:7.1f} Nm"
    )

    fuel_gauge_fill.set_width(0.30 * fuel_fraction)

    if fuel_percent > 50:
        fuel_gauge_fill.set_facecolor("green")
    elif fuel_percent > 20:
        fuel_gauge_fill.set_facecolor("orange")
    else:
        fuel_gauge_fill.set_facecolor("red")

    # ----------------------------------------
    # CAMERA TRACKING
    # ----------------------------------------

    camera_width = 20
    camera_height = 20

    ax.set_xlim(
        x - camera_width / 2,
        x + camera_width / 2
    )

    ax.set_ylim(
        y - camera_height / 2,
        y + camera_height / 2
    )

    # ----------------------------------------
    # UPDATE OVERVIEW MAP
    # ----------------------------------------

    overview_marker.set_data(
        [x],
        [y]
    )

    camera_rectangle.set_xy((
        x - camera_width / 2,
        y - camera_height / 2
    ))

    return (
        spacecraft,
        left_leg,
        right_leg,
        left_foot,
        right_foot,
        engine_nozzle,
        main_flame,
        *rcs_markers.values(),
        *rcs_plumes.values(),
        trajectory,
        center_marker,
        info,
        fuel_gauge_background,
        fuel_gauge_fill,
        fuel_gauge_label,
        overview_marker,
        camera_rectangle,
    )


# ============================================================
# 17. START ANIMATION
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
