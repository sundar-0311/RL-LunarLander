import numpy as np
import matplotlib.pyplot as plt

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

# Thrust derived from rocket propulsion equation
thrust = fuel_consumption * exhaust_velocity

theta = 30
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

while time < simulation_time:

    # ----------------------------------------------
    # CURRENT SPACECRAFT MASS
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

    mass_after = dry_mass + fuel_mass

    # ----------------------------------------------
    # ROCKET PROPULSION
    # ----------------------------------------------

    if fuel_used > 0:

        delta_v = exhaust_velocity * np.log(
            mass_before / mass_after
        )

        delta_vx = delta_v * np.sin(theta_rad)
        delta_vy = delta_v * np.cos(theta_rad)

        # Actual average acceleration during this step
        ax = delta_vx / dt
        ay_propulsion = delta_vy / dt

        current_thrust = thrust

    else:

        delta_vx = 0
        delta_vy = 0

        ax = 0
        ay_propulsion = 0

        current_thrust = 0

    # ----------------------------------------------
    # GRAVITY
    # ----------------------------------------------

    ay = ay_propulsion - gravity

    # ----------------------------------------------
    # UPDATE VELOCITY
    # ----------------------------------------------

    vx += delta_vx

    vy += delta_vy - gravity * dt

    # ----------------------------------------------
    # UPDATE POSITION
    # ----------------------------------------------

    x += vx * dt
    y += vy * dt

    # ----------------------------------------------
    # STORE SIMULATION DATA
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

    time += dt
    times.append(time)


# ==================================================
# 7. FINAL SIMULATION RESULTS
# ==================================================

print("\n======================================")
print("     VARIABLE MASS 2D SIMULATION")
print("======================================")

print("\nPHYSICAL PARAMETERS")

print(f"Dry Mass: {dry_mass:.2f} kg")
print(f"Initial Fuel: {initial_fuel:.2f} kg")
print(f"Initial Total Mass: {dry_mass + initial_fuel:.2f} kg")

print(f"Exhaust Velocity: {exhaust_velocity:.2f} m/s")
print(f"Fuel Consumption: {fuel_consumption:.2f} kg/s")
print(f"Engine Thrust: {thrust:.2f} N")

print("\nFINAL SPACECRAFT STATE")

print(f"Final Mass: {mass_history[-1]:.2f} kg")
print(f"Remaining Fuel: {fuel_history[-1]:.2f} kg")

print(f"Fuel Consumed: {initial_fuel - fuel_mass:.2f} kg")

print(f"Horizontal Position: {x:.4f} m")
print(f"Vertical Position: {y:.4f} m")

print(f"Horizontal Velocity: {vx:.4f} m/s")
print(f"Vertical Velocity: {vy:.4f} m/s")

print(f"Horizontal Acceleration: {acceleration_x[-1]:.4f} m/s²")
print(f"Vertical Acceleration: {acceleration_y[-1]:.4f} m/s²")

print("\n======================================")


# ==================================================
# 8. PHYSICS VISUALIZATION
# ==================================================

fig, plots = plt.subplots(
    3, 2,
    figsize=(14, 14)
)

# ----------------------------------------------
# GRAPH 1: POSITION VS TIME
# ----------------------------------------------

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


# ----------------------------------------------
# GRAPH 2: VELOCITY VS TIME
# ----------------------------------------------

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


# ----------------------------------------------
# GRAPH 3: ACCELERATION VS TIME
# ----------------------------------------------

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


# ----------------------------------------------
# GRAPH 4: MASS VS TIME
# ----------------------------------------------

plots[1, 1].plot(
    times,
    mass_history,
    label="Spacecraft Mass"
)

plots[1, 1].set_title("Spacecraft Mass vs Time")
plots[1, 1].set_xlabel("Time (s)")
plots[1, 1].set_ylabel("Mass (kg)")
plots[1, 1].legend()
plots[1, 1].grid(True)


# ----------------------------------------------
# GRAPH 5: FUEL VS TIME
# ----------------------------------------------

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


# ----------------------------------------------
# GRAPH 6: THRUST VS TIME
# ----------------------------------------------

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


# ==================================================
# 9. DISPLAY GRAPHS
# ==================================================

plt.tight_layout()
plt.show()