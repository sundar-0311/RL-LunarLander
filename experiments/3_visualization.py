
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.patches import Polygon

# ==========================================
# 1. PHYSICAL PARAMETERS
# ==========================================

mass = 1000
gravity = 1.62

theta = 30

# Simulation parameters
dt = 0.02
simulation_time = 10


# ==========================================
# 2. INITIAL CONDITIONS
# ==========================================

x = 0
y = 100

vx = 0
vy = 0


# ==========================================
# 3. ENGINE CONTROL
# ==========================================

def engine_control(time):

    if time < 3:
        return 2000

    elif time < 6:
        return 1620

    else:
        return 0


# ==========================================
# 4. INITIALIZE HISTORY ARRAYS
# ==========================================

positions_x = []
positions_y = []

velocities_x = []
velocities_y = []

times = []

thrust_history = []

acceleration_x = []
acceleration_y = []


# ==========================================
# 5. PHYSICS SIMULATION
# ==========================================

time = 0

theta_rad = np.radians(theta)

while time <= simulation_time:

    # Get current engine thrust
    current_thrust = engine_control(time)

    # Calculate thrust components
    Tx = current_thrust * np.sin(theta_rad)
    Ty = current_thrust * np.cos(theta_rad)

    # Calculate acceleration
    ax = Tx / mass
    ay = (Ty - mass * gravity) / mass

    # Store current state
    positions_x.append(x)
    positions_y.append(y)

    velocities_x.append(vx)
    velocities_y.append(vy)

    times.append(time)

    thrust_history.append(current_thrust)

    acceleration_x.append(ax)
    acceleration_y.append(ay)

    # Update velocity
    vx += ax * dt
    vy += ay * dt

    # Update position
    x += vx * dt
    y += vy * dt

    # Update time
    time += dt


# ==========================================
# 6. CREATE VISUAL ENVIRONMENT
# ==========================================

fig, ax_plot = plt.subplots(figsize=(10, 7))

ax_plot.set_xlim(-10, 70)
ax_plot.set_ylim(0, 120)

ax_plot.set_xlabel("Horizontal Position (m)")
ax_plot.set_ylabel("Vertical Position (m)")

ax_plot.set_title("Autonomous Lunar Lander - Variable Thrust Simulation")

ax_plot.grid(True, alpha=0.3)

# Lunar surface
ax_plot.axhline(
    y=0,
    color="black",
    linewidth=2
)


# ==========================================
# 7. SPACECRAFT GEOMETRY
# ==========================================

# Main spacecraft body

body_points = np.array([
    [-2, 0],
    [-2, 5],
    [-1, 7],
    [1, 7],
    [2, 5],
    [2, 0]
])

lander = Polygon(
    body_points,
    closed=True,
    facecolor="gray",
    edgecolor="black"
)

ax_plot.add_patch(lander)


# Landing legs

left_leg, = ax_plot.plot(
    [],
    [],
    "k-",
    linewidth=2
)

right_leg, = ax_plot.plot(
    [],
    [],
    "k-",
    linewidth=2
)


# Engine nozzle

engine, = ax_plot.plot(
    [],
    [],
    color="black",
    linewidth=4
)


# Thrust flame

flame, = ax_plot.plot(
    [],
    [],
    color="orange",
    linewidth=3
)


# Trajectory

trajectory, = ax_plot.plot(
    [],
    [],
    "b--",
    linewidth=1.5
)


# Information display

info = ax_plot.text(
    0.02,
    0.95,
    "",
    transform=ax_plot.transAxes,
    verticalalignment="top",
    fontsize=10
)


# ==========================================
# 8. ANIMATION UPDATE FUNCTION
# ==========================================

def update(frame):

    current_x = positions_x[frame]
    current_y = positions_y[frame]

    current_vx = velocities_x[frame]
    current_vy = velocities_y[frame]

    current_thrust = thrust_history[frame]

    current_ax = acceleration_x[frame]
    current_ay = acceleration_y[frame]

    # Move spacecraft body

    moved_body = body_points + np.array([
        current_x,
        current_y
    ])

    lander.set_xy(moved_body)

    # Update landing legs

    left_leg.set_data(
        [current_x - 1.5, current_x - 3],
        [current_y, current_y - 3]
    )

    right_leg.set_data(
        [current_x + 1.5, current_x + 3],
        [current_y, current_y - 3]
    )

    # Update engine nozzle

    engine.set_data(
        [current_x - 0.7, current_x + 0.7],
        [current_y, current_y]
    )

    # Update thrust flame

    if current_thrust > 0:

        flame_length = 3 * (current_thrust / 2000)

        flame.set_data(
            [current_x, current_x],
            [
                current_y - 0.5,
                current_y - 0.5 - flame_length
            ]
        )

    else:

        flame.set_data([], [])

    # Update trajectory

    trajectory.set_data(
        positions_x[:frame + 1],
        positions_y[:frame + 1]
    )

    # Update simulation information

    info.set_text(
        f"Time: {times[frame]:.2f} s\n"
        f"Altitude: {current_y:.2f} m\n"
        f"Horizontal Position: {current_x:.2f} m\n"
        f"Horizontal Velocity: {current_vx:.2f} m/s\n"
        f"Vertical Velocity: {current_vy:.2f} m/s\n"
        f"Thrust: {current_thrust:.0f} N\n"
        f"Horizontal Acceleration: {current_ax:.3f} m/s²\n"
        f"Vertical Acceleration: {current_ay:.3f} m/s²"
    )

    return (
        lander,
        left_leg,
        right_leg,
        engine,
        flame,
        trajectory,
        info
    )


# ==========================================
# 9. START ANIMATION
# ==========================================

ani = animation.FuncAnimation(
    fig,
    update,
    frames=len(times),
    interval=20,
    blit=False,
    repeat=False
)

plt.tight_layout()
plt.show()


# ==========================================
# PHASE 5.7 - TRAJECTORY ANALYSIS
# ==========================================

# Create four separate graphs

fig, plots = plt.subplots(4, 1, figsize=(12, 16))

# ==========================================
# GRAPH 1 - POSITION VS TIME
# ==========================================

plots[0].plot(
    times,
    positions_x,
    label="Horizontal Position",
    color="blue"
)

plots[0].plot(
    times,
    positions_y,
    label="Vertical Position",
    color="green"
)

plots[0].set_title("Position vs Time")
plots[0].set_xlabel("Time (seconds)")
plots[0].set_ylabel("Position (meters)")
plots[0].legend()
plots[0].grid(True, alpha=0.3)


# ==========================================
# GRAPH 2 - VELOCITY VS TIME
# ==========================================

plots[1].plot(
    times,
    velocities_x,
    label="Horizontal Velocity",
    color="blue"
)

plots[1].plot(
    times,
    velocities_y,
    label="Vertical Velocity",
    color="red"
)

plots[1].set_title("Velocity vs Time")
plots[1].set_xlabel("Time (seconds)")
plots[1].set_ylabel("Velocity (m/s)")
plots[1].legend()
plots[1].grid(True, alpha=0.3)


# ==========================================
# GRAPH 3 - ACCELERATION VS TIME
# ==========================================

plots[2].plot(
    times,
    acceleration_x,
    label="Horizontal Acceleration",
    color="blue"
)

plots[2].plot(
    times,
    acceleration_y,
    label="Vertical Acceleration",
    color="red"
)

plots[2].set_title("Acceleration vs Time")
plots[2].set_xlabel("Time (seconds)")
plots[2].set_ylabel("Acceleration (m/s²)")
plots[2].legend()
plots[2].grid(True, alpha=0.3)


# ==========================================
# GRAPH 4 - THRUST VS TIME
# ==========================================

plots[3].plot(
    times,
    thrust_history,
    label="Engine Thrust",
    color="orange"
)

plots[3].set_title("Engine Thrust vs Time")
plots[3].set_xlabel("Time (seconds)")
plots[3].set_ylabel("Thrust (N)")
plots[3].legend()
plots[3].grid(True, alpha=0.3)


# ==========================================
# DISPLAY ALL GRAPHS
# ==========================================

plt.tight_layout()
plt.show()

