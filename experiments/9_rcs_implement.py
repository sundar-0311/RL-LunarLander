import numpy as np
import matplotlib.pyplot as plt

# ==========================================
# RCS ATTITUDE CONTROL SIMULATOR
# PHASE 6.5.1
# ==========================================

# Project convention:
# Positive theta = Tilt right
# Negative theta = Tilt left


# ==========================================
# SPACECRAFT PARAMETERS
# ==========================================

mass = 1000

width = 2
height = 4

moment_of_inertia = (1 / 12) * mass * (
    width**2 + height**2
)


# ==========================================
# RCS THRUSTER CONFIGURATION
# ==========================================

# Thruster positions relative to COM

upper_position = np.array([0, 2])

lower_position = np.array([0, -2])


# Forces acting ON the spacecraft

upper_force = np.array([10, 0])

lower_force = np.array([-10, 0])


# ==========================================
# TORQUE CALCULATION
# ==========================================

def calculate_torque(position, force):

    rx = position[0]
    ry = position[1]

    fx = force[0]
    fy = force[1]

    # Project-specific sign convention
    torque = ry * fx - rx * fy

    return torque


# ==========================================
# INDIVIDUAL TORQUES
# ==========================================

torque_upper = calculate_torque(
    upper_position,
    upper_force
)

torque_lower = calculate_torque(
    lower_position,
    lower_force
)


# ==========================================
# TOTAL FORCE AND TORQUE
# ==========================================

net_force = upper_force + lower_force

total_torque = torque_upper + torque_lower


# ==========================================
# ANGULAR ACCELERATION
# ==========================================

angular_acceleration = (
    total_torque / moment_of_inertia
)


# ==========================================
# DISPLAY INITIAL CALCULATIONS
# ==========================================

print("====================================")
print("RCS ATTITUDE CONTROL")
print("====================================")

print("Spacecraft Mass:", mass, "kg")

print("Moment of Inertia:",
      moment_of_inertia, "kg.m^2")

print("\nUpper Thruster Torque:",
      torque_upper, "N.m")

print("Lower Thruster Torque:",
      torque_lower, "N.m")

print("Total Torque:",
      total_torque, "N.m")

print("Net Force:", net_force, "N")

print("Angular Acceleration:",
      angular_acceleration, "rad/s^2")


# ==========================================
# SIMULATION PARAMETERS
# ==========================================

dt = 0.02

simulation_time = 20

steps = int(simulation_time / dt)


# ==========================================
# ARRAYS
# ==========================================

time = np.zeros(steps + 1)

theta = np.zeros(steps + 1)

omega = np.zeros(steps + 1)

alpha = np.zeros(steps + 1)


# ==========================================
# INITIAL CONDITIONS
# ==========================================

theta[0] = 0

omega[0] = 0


# ==========================================
# ROTATIONAL SIMULATION
# ==========================================

for i in range(steps):

    # Constant RCS torque
    alpha[i] = angular_acceleration

    # Update angular velocity
    omega[i + 1] = (
        omega[i] + alpha[i] * dt
    )

    # Update orientation
    theta[i + 1] = (
        theta[i] + omega[i + 1] * dt
    )

    # Update time
    time[i + 1] = time[i] + dt


alpha[-1] = angular_acceleration


# ==========================================
# FINAL RESULTS
# ==========================================

print("\n====================================")
print("SIMULATION RESULTS")
print("====================================")

print("Final Orientation:",
      np.degrees(theta[-1]), "degrees")

print("Final Angular Velocity:",
      omega[-1], "rad/s")

print("Final Angular Acceleration:",
      alpha[-1], "rad/s^2")


# ==========================================
# VISUALIZATION
# ==========================================

plt.figure(figsize=(10, 9))


# Angular displacement

plt.subplot(3, 1, 1)

plt.plot(time, np.degrees(theta))

plt.title("Spacecraft Orientation")

plt.ylabel("Angle (degrees)")

plt.grid(True)


# Angular velocity

plt.subplot(3, 1, 2)

plt.plot(time, omega)

plt.title("Angular Velocity")

plt.ylabel("Velocity (rad/s)")

plt.grid(True)


# Angular acceleration

plt.subplot(3, 1, 3)

plt.plot(time, alpha)

plt.title("Angular Acceleration")

plt.xlabel("Time (seconds)")

plt.ylabel("Acceleration (rad/s²)")

plt.grid(True)


plt.tight_layout()

plt.show()