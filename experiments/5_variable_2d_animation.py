
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.patches import Polygon

# ==================================================
# 1. PHYSICAL PARAMETERS
# ==================================================

dry_mass = 800.0
initial_fuel = 200.0

gravity = 1.62

# ==================================================
# 2. ENGINE PARAMETERS
# ==================================================

exhaust_velocity = 400.0
fuel_consumption = 5.0

# Thrust calculated using rocket equation
thrust = fuel_consumption * exhaust_velocity

theta = 30.0
theta_rad = np.radians(theta)

# ==================================================
# 3. SIMULATION PARAMETERS
# ==================================================

dt = 0.02
simulation_time = 10.0

# ==================================================
# 4. INITIAL CONDITIONS
# ==================================================

x = 0.0
y = 100.0

vx = 0.0
vy = 0.0

fuel_mass = initial_fuel

time = 0.0

# ==================================================
# 5. HISTORY ARRAYS
# ==================================================

positions_x = []
positions_y = []

velocities_x = []
velocities_y = []

mass_history = []
fuel_history = []

thrust_history = []

acceleration_x = []
acceleration_y = []

times = []

# ==================================================
# 6. PHYSICS SIMULATION
# ==================================================

# Store initial state

positions_x.append(x)
positions_y.append(y)

velocities_x.append(vx)
velocities_y.append(vy)

mass_history.append(dry_mass + fuel_mass)
fuel_history.append(fuel_mass)

thrust_history.append(thrust if fuel_mass > 0 else 0)

acceleration_x.append(0.0)
acceleration_y.append(-gravity)

times.append(time)

# Run simulation

while time < simulation_time:

    # ----------------------------------------------
    # CURRENT MASS
    # ----------------------------------------------

    mass_before = dry_mass + fuel_mass

    # ----------------------------------------------
    # FUEL CONSUMPTION
    # ----------------------------------------------

    fuel_used = min(
        fuel_consumption * dt,
        fuel_mass
    )

    fuel_mass -= fuel_used

    # Prevent floating-point negative fuel
    fuel_mass = max(0.0, fuel_mass)

    mass_after = dry_mass + fuel_mass

    # ----------------------------------------------
    # ROCKET PROPULSION
    # ----------------------------------------------

    if fuel_used > 0:

        delta_v = exhaust_velocity * np.log(
            mass_before / mass_after
        )

        # Resolve thrust into components

        delta_vx = delta_v * np.sin(theta_rad)
        delta_vy = delta_v * np.cos(theta_rad)

        current_thrust = thrust

    else:

        delta_vx = 0.0
        delta_vy = 0.0

        current_thrust = 0.0

    # ----------------------------------------------
    # GRAVITY
    # ----------------------------------------------

    gravity_delta_v = -gravity * dt

    # ----------------------------------------------
    # TOTAL ACCELERATION
    # ----------------------------------------------

    ax = delta_vx / dt

    ay = (delta_vy / dt) - gravity

    # ----------------------------------------------
    # UPDATE VELOCITY
    # ----------------------------------------------

    vx += delta_vx

    vy += delta_vy + gravity_delta_v

    # ----------------------------------------------
    # UPDATE POSITION
    # ----------------------------------------------

    x += vx * dt

    y += vy * dt

    # ----------------------------------------------
    # UPDATE TIME
    # ----------------------------------------------

    time += dt

    # ----------------------------------------------
    # STORE UPDATED STATE
    # ----------------------------------------------

    positions_x.append(x)
    positions_y.append(y)

    velocities_x.append(vx)
    velocities_y.append(vy)

    mass_history.append(mass_after)
    fuel_history.append(fuel_mass)

    thrust_history.append(current_thrust)

    acceleration_x.append(ax)
    acceleration_y.append(ay)

    times.append(time)


# ==================================================
# 7. PRINT SIMULATION RESULTS
# ==================================================

print("\n==========================================")
print(" VARIABLE MASS 2D LUNAR LANDER SIMULATION")
print("==========================================")

print("\nINITIAL CONDITIONS")

print(f"Dry Mass: {dry_mass:.2f} kg")
print(f"Initial Fuel: {initial_fuel:.2f} kg")
print(f"Initial Total Mass: {dry_mass + initial_fuel:.2f} kg")

print("\nENGINE PARAMETERS")

print(f"Exhaust Velocity: {exhaust_velocity:.2f} m/s")
print(f"Fuel Consumption: {fuel_consumption:.2f} kg/s")
print(f"Engine Thrust: {thrust:.2f} N")
print(f"Engine Angle: {theta:.2f} degrees")

print("\nFINAL RESULTS")

print(f"Final Mass: {mass_history[-1]:.2f} kg")
print(f"Remaining Fuel: {fuel_history[-1]:.2f} kg")

print(f"Fuel Consumed: {initial_fuel - fuel_history[-1]:.2f} kg")

print(f"Horizontal Position: {positions_x[-1]:.4f} m")
print(f"Vertical Position: {positions_y[-1]:.4f} m")

print(f"Horizontal Velocity: {velocities_x[-1]:.4f} m/s")
print(f"Vertical Velocity: {velocities_y[-1]:.4f} m/s")

print("\n==========================================")


# ==================================================
# 8. CREATE ANIMATION ENVIRONMENT
# ==================================================

fig, ax_plot = plt.subplots(figsize=(11, 8))

# Dynamic viewing limits

x_min = min(positions_x) - 15
x_max = max(positions_x) + 15

y_min = min(0, min(positions_y) - 10)
y_max = max(positions_y) + 20

ax_plot.set_xlim(x_min, x_max)
ax_plot.set_ylim(y_min, y_max)

ax_plot.set_xlabel("Horizontal Position (m)")
ax_plot.set_ylabel("Vertical Position (m)")

ax_plot.set_title(
    "Variable-Mass Autonomous Lunar Lander"
)

ax_plot.grid(True, alpha=0.3)

# Lunar surface

ax_plot.axhline(
    y=0,
    color="black",
    linewidth=2
)


# ==================================================
# 9. SPACECRAFT GEOMETRY
# ==================================================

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


# Engine flame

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


# Information panel

info = ax_plot.text(
    0.02,
    0.97,
    "",
    transform=ax_plot.transAxes,
    verticalalignment="top",
    fontsize=9,
    bbox=dict(
        facecolor="white",
        alpha=0.8
    )
)


# ==================================================
# 10. ANIMATION UPDATE FUNCTION
# ==================================================

def update(frame):

    current_x = positions_x[frame]
    current_y = positions_y[frame]

    current_vx = velocities_x[frame]
    current_vy = velocities_y[frame]

    current_mass = mass_history[frame]
    current_fuel = fuel_history[frame]

    current_thrust = thrust_history[frame]

    current_ax = acceleration_x[frame]
    current_ay = acceleration_y[frame]

    # ----------------------------------------------
    # MOVE SPACECRAFT BODY
    # ----------------------------------------------

    moved_body = body_points + np.array([
        current_x,
        current_y
    ])

    lander.set_xy(moved_body)

    # ----------------------------------------------
    # UPDATE LANDING LEGS
    # ----------------------------------------------

    left_leg.set_data(
        [current_x - 1.5, current_x - 3],
        [current_y, current_y - 3]
    )

    right_leg.set_data(
        [current_x + 1.5, current_x + 3],
        [current_y, current_y - 3]
    )

    # ----------------------------------------------
    # UPDATE ENGINE NOZZLE
    # ----------------------------------------------

    exhaust_x = -np.sin(theta_rad)
    exhaust_y = -np.cos(theta_rad)

    nozzle_length = 1.5

    engine.set_data(
        [
            current_x,
            current_x + exhaust_x * nozzle_length
        ],
        [
            current_y,
            current_y + exhaust_y * nozzle_length
        ]
    )

    # ----------------------------------------------
    # UPDATE ENGINE FLAME
    # ----------------------------------------------

    if current_thrust > 0:

        flame_length = 3.0 * (
            current_thrust / thrust
        )

        flame.set_data(
            [
                current_x + exhaust_x * nozzle_length,
                current_x + exhaust_x * (nozzle_length + flame_length)
            ],
            [
                current_y + exhaust_y * nozzle_length,
                current_y + exhaust_y * (nozzle_length + flame_length)
            ]
        )

    else:

        flame.set_data([], [])

    # ----------------------------------------------
    # UPDATE TRAJECTORY
    # ----------------------------------------------

    trajectory.set_data(
        positions_x[:frame + 1],
        positions_y[:frame + 1]
    )

    # ----------------------------------------------
    # UPDATE INFORMATION PANEL
    # ----------------------------------------------

    info.set_text(
        f"Time: {times[frame]:.2f} s\n"
        f"Altitude: {current_y:.2f} m\n"
        f"Horizontal Position: {current_x:.2f} m\n"
        f"Horizontal Velocity: {current_vx:.2f} m/s\n"
        f"Vertical Velocity: {current_vy:.2f} m/s\n"
        f"Spacecraft Mass: {current_mass:.2f} kg\n"
        f"Remaining Fuel: {current_fuel:.2f} kg\n"
        f"Engine Thrust: {current_thrust:.2f} N\n"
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


# ==================================================
# 11. START ANIMATION
# ==================================================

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


# ==================================================
# 12. PHYSICS ANALYSIS GRAPHS
# ==================================================

fig, plots = plt.subplots(
    3,
    2,
    figsize=(14, 16),
    constrained_layout=True
)


# GRAPH 1: POSITION VS TIME

plots[0, 0].plot(
    times,
    positions_x,
    label="Horizontal Position"
)

plots[0, 0].plot(
    times,
    positions_y,
    label="Vertical Position"
)

plots[0, 0].set_title("Position vs Time")
plots[0, 0].set_xlabel("Time (s)")
plots[0, 0].set_ylabel("Position (m)")
plots[0, 0].legend()
plots[0, 0].grid(True)


# GRAPH 2: VELOCITY VS TIME

plots[0, 1].plot(
    times,
    velocities_x,
    label="Horizontal Velocity"
)

plots[0, 1].plot(
    times,
    velocities_y,
    label="Vertical Velocity"
)

plots[0, 1].set_title("Velocity vs Time")
plots[0, 1].set_xlabel("Time (s)")
plots[0, 1].set_ylabel("Velocity (m/s)")
plots[0, 1].legend()
plots[0, 1].grid(True)


# GRAPH 3: ACCELERATION VS TIME

plots[1, 0].plot(
    times,
    acceleration_x,
    label="Horizontal Acceleration"
)

plots[1, 0].plot(
    times,
    acceleration_y,
    label="Vertical Acceleration"
)

plots[1, 0].set_title("Acceleration vs Time")
plots[1, 0].set_xlabel("Time (s)")
plots[1, 0].set_ylabel("Acceleration (m/s²)")
plots[1, 0].legend()
plots[1, 0].grid(True)


# GRAPH 4: SPACECRAFT MASS VS TIME

plots[1, 1].plot(
    times,
    mass_history,
    label="Spacecraft Mass"
)

plots[1, 1].set_title("Mass vs Time")
plots[1, 1].set_xlabel("Time (s)")
plots[1, 1].set_ylabel("Mass (kg)")
plots[1, 1].legend()
plots[1, 1].grid(True)


# GRAPH 5: FUEL VS TIME

plots[2, 0].plot(
    times,
    fuel_history,
    label="Remaining Fuel"
)

plots[2, 0].set_title("Fuel Consumption vs Time")
plots[2, 0].set_xlabel("Time (s)")
plots[2, 0].set_ylabel("Fuel Mass (kg)")
plots[2, 0].legend()
plots[2, 0].grid(True)


# GRAPH 6: THRUST VS TIME

plots[2, 1].plot(
    times,
    thrust_history,
    label="Engine Thrust"
)

plots[2, 1].set_title("Engine Thrust vs Time")
plots[2, 1].set_xlabel("Time (s)")
plots[2, 1].set_ylabel("Thrust (N)")
plots[2, 1].legend()
plots[2, 1].grid(True)


# DISPLAY GRAPHS

plt.show()
