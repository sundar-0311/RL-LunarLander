# =========================================
# VERTICAL LANDER - IMPROVED ROCKET MODEL
# =========================================

import matplotlib.pyplot as plt
import math

# =========================================
# 1. PHYSICAL PARAMETERS
# =========================================

dry_mass = 800.0
fuel_mass = 200.0

gravity = 1.62  # Lunar gravity (m/s²)

# =========================================
# 2. ENGINE PARAMETERS
# =========================================

fuel_consumption_rate = 5.0  # kg/s
exhaust_velocity = 400.0     # m/s

# Thrust calculated using rocket physics
thrust_power = fuel_consumption_rate * exhaust_velocity

# =========================================
# 3. INITIAL CONDITIONS
# =========================================

height = 100.0       # Initial altitude (m)
velocity = 0.0       # Initial vertical velocity (m/s)

# =========================================
# 4. SIMULATION PARAMETERS
# =========================================

dt = 0.02
simulation_time = 20.0

time = 0.0
steps = int(simulation_time / dt)

experiment = "variable_mass"

# =========================================
# 5. INITIAL INFORMATION
# =========================================

print("\nROCKET PROPULSION SIMULATION")
print("--------------------------------")

print(f"Engine thrust: {thrust_power:.2f} N")
print(f"Exhaust velocity: {exhaust_velocity:.2f} m/s")
print(f"Fuel consumption: {fuel_consumption_rate:.2f} kg/s")
print(f"Initial mass: {dry_mass + fuel_mass:.2f} kg")

# =========================================
# 6. DATA COLLECTION
# =========================================

time_values = []
height_values = []
velocity_values = []
acceleration_values = []
fuel_values = []
mass_values = []

# =========================================
# 7. SIMULATION LOOP
# =========================================

for step in range(steps):

    # -------------------------------------
    # A. Calculate mass before fuel usage
    # -------------------------------------

    mass_before = dry_mass + fuel_mass

    # -------------------------------------
    # B. Calculate fuel consumption
    # -------------------------------------

    if experiment == "variable_mass" and fuel_mass > 0:

        fuel_used = min(
            fuel_consumption_rate * dt,
            fuel_mass
        )

    else:

        fuel_used = 0.0

    # -------------------------------------
    # C. Calculate mass after fuel usage
    # -------------------------------------

    fuel_after = fuel_mass - fuel_used

    mass_after = dry_mass + fuel_after

    # -------------------------------------
    # D. Calculate propulsion delta-v
    # -------------------------------------

    if fuel_used > 0:

        delta_v_propulsion = exhaust_velocity * math.log(
            mass_before / mass_after
        )

    else:

        delta_v_propulsion = 0.0

    # -------------------------------------
    # E. Calculate gravity delta-v
    # -------------------------------------

    delta_v_gravity = -gravity * dt

    # -------------------------------------
    # F. Calculate total delta-v
    # -------------------------------------

    delta_v = delta_v_propulsion + delta_v_gravity

    # -------------------------------------
    # G. Update velocity
    # -------------------------------------

    previous_velocity = velocity

    velocity += delta_v

    # Average acceleration over timestep
    acceleration = (velocity - previous_velocity) / dt

    # -------------------------------------
    # H. Update position
    # -------------------------------------

    height += velocity * dt

    # -------------------------------------
    # I. Update fuel and mass
    # -------------------------------------

    fuel_mass = fuel_after

    total_mass = dry_mass + fuel_mass

    # -------------------------------------
    # J. Update time
    # -------------------------------------

    time += dt

    # -------------------------------------
    # K. Ground collision detection
    # -------------------------------------

    if height <= 0:

        height = 0.0

        impact_velocity = abs(velocity)

        print("\nLANDING DETECTED")

        if impact_velocity <= 2.0:
            print("SUCCESS: Safe landing!")

        else:
            print("CRASH: Landing velocity too high!")

        print(f"Impact velocity: {impact_velocity:.2f} m/s")

        # Record final landing state
        time_values.append(time)
        height_values.append(height)
        velocity_values.append(velocity)
        acceleration_values.append(acceleration)
        fuel_values.append(fuel_mass)
        mass_values.append(total_mass)

        break

    # -------------------------------------
    # L. Store simulation data
    # -------------------------------------

    time_values.append(time)
    height_values.append(height)
    velocity_values.append(velocity)
    acceleration_values.append(acceleration)
    fuel_values.append(fuel_mass)
    mass_values.append(total_mass)

    # -------------------------------------
    # M. Print periodic results
    # -------------------------------------

    if step % 50 == 0:

        print(
            f"Time: {time:.2f}s | "
            f"Mass: {total_mass:.2f}kg | "
            f"Fuel: {fuel_mass:.2f}kg | "
            f"Height: {height:.2f}m | "
            f"Velocity: {velocity:.2f}m/s | "
            f"Acceleration: {acceleration:.2f}m/s²"
        )

# =========================================
# 8. FINAL SIMULATION RESULTS
# =========================================

print("\nSIMULATION COMPLETED")
print("--------------------------------")

print(f"Final time: {time:.2f} s")
print(f"Final height: {height:.2f} m")
print(f"Final velocity: {velocity:.2f} m/s")
print(f"Remaining fuel: {fuel_mass:.2f} kg")
print(f"Final spacecraft mass: {dry_mass + fuel_mass:.2f} kg")

# =========================================
# 9. TSIOLKOVSKY ROCKET EQUATION
# =========================================

initial_mass = dry_mass + 200.0
final_mass = dry_mass + fuel_mass

propulsion_delta_v = exhaust_velocity * math.log(
    initial_mass / final_mass
)

gravity_delta_v = -gravity * time

theoretical_net_delta_v = propulsion_delta_v + gravity_delta_v

print("\nROCKET EQUATION RESULTS")
print("--------------------------------")

print(f"Initial mass: {initial_mass:.2f} kg")
print(f"Final mass: {final_mass:.2f} kg")
print(f"Exhaust velocity: {exhaust_velocity:.2f} m/s")

print(
    f"Ideal propulsion delta-v: "
    f"{propulsion_delta_v:.2f} m/s"
)

print(
    f"Gravity contribution: "
    f"{gravity_delta_v:.2f} m/s"
)

print(
    f"Theoretical net velocity change: "
    f"{theoretical_net_delta_v:.2f} m/s"
)

print(
    f"Simulated final velocity: "
    f"{velocity:.2f} m/s"
)

# =========================================
# 10. VISUALIZATION
# =========================================

# Height vs Time
plt.figure()
plt.plot(time_values, height_values)
plt.xlabel("Time (seconds)")
plt.ylabel("Height (meters)")
plt.title("Lander Height vs Time")
plt.grid()
plt.tight_layout()

# Velocity vs Time
plt.figure()
plt.plot(time_values, velocity_values)
plt.xlabel("Time (seconds)")
plt.ylabel("Velocity (m/s)")
plt.title("Lander Velocity vs Time")
plt.grid()
plt.tight_layout()

# Acceleration vs Time
plt.figure()
plt.plot(time_values, acceleration_values)
plt.xlabel("Time (seconds)")
plt.ylabel("Acceleration (m/s²)")
plt.title("Lander Acceleration vs Time")
plt.grid()
plt.tight_layout()

# Fuel vs Time
plt.figure()
plt.plot(time_values, fuel_values)
plt.xlabel("Time (seconds)")
plt.ylabel("Fuel remaining (kg)")
plt.title("Fuel Consumption vs Time")
plt.grid()
plt.tight_layout()

# Mass vs Time
plt.figure()
plt.plot(time_values, mass_values)
plt.xlabel("Time (seconds)")
plt.ylabel("Spacecraft mass (kg)")
plt.title("Spacecraft Mass vs Time")
plt.grid()
plt.tight_layout()

plt.show()
