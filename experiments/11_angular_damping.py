import numpy as np
import matplotlib.pyplot as plt

# ==========================================
# ANGULAR DAMPING SIMULATOR
# PHASE 6.5.3
# ==========================================

# ==========================================
# SPACECRAFT PARAMETERS
# ==========================================

mass = 1000

width = 2
height = 4

moment_of_inertia = (
    (1 / 12) * mass * (width**2 + height**2)
)


# ==========================================
# DAMPING PARAMETERS
# ==========================================

damping_coefficient = 500

initial_theta = np.radians(30)

initial_omega = 1.0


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

damping_torque = np.zeros(steps + 1)


# ==========================================
# INITIAL CONDITIONS
# ==========================================

theta[0] = initial_theta

omega[0] = initial_omega


# ==========================================
# ANGULAR DAMPING SIMULATION
# ==========================================

for i in range(steps):

    # Calculate damping torque
    damping_torque[i] = (
        -damping_coefficient * omega[i]
    )

    # Calculate angular acceleration
    alpha[i] = (
        damping_torque[i] / moment_of_inertia
    )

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


# Final values

damping_torque[-1] = (
    -damping_coefficient * omega[-1]
)

alpha[-1] = (
    damping_torque[-1] / moment_of_inertia
)


# ==========================================
# DISPLAY RESULTS
# ==========================================

print("====================================")
print("ANGULAR DAMPING SIMULATOR")
print("====================================")

print(f"Mass: {mass} kg")

print(f"Moment of Inertia: {moment_of_inertia:.4f} kg.m^2")

print(f"Damping Coefficient: {damping_coefficient}")

print(f"Initial Orientation: {np.degrees(initial_theta):.2f} degrees")

print(f"Initial Angular Velocity: {initial_omega:.4f} rad/s")

print(f"Initial Damping Torque: {damping_torque[0]:.4f} N.m")

print(f"Initial Angular Acceleration: {alpha[0]:.6f} rad/s^2")

print("\n====================================")
print("FINAL RESULTS")
print("====================================")

print(f"Final Orientation: {np.degrees(theta[-1]):.4f} degrees")

print(f"Final Angular Velocity: {omega[-1]:.6f} rad/s")

print(f"Final Angular Acceleration: {alpha[-1]:.6f} rad/s^2")

print(f"Final Damping Torque: {damping_torque[-1]:.6f} N.m")


# ==========================================
# VISUALIZATION
# ==========================================

plt.figure(figsize=(11, 11))


# Orientation

plt.subplot(4, 1, 1)

plt.plot(time, np.degrees(theta))

plt.title("Spacecraft Orientation")

plt.ylabel("Angle (degrees)")

plt.grid(True)


# Angular velocity

plt.subplot(4, 1, 2)

plt.plot(time, omega)

plt.title("Angular Velocity")

plt.ylabel("Velocity (rad/s)")

plt.grid(True)


# Angular acceleration

plt.subplot(4, 1, 3)

plt.plot(time, alpha)

plt.title("Angular Acceleration")

plt.ylabel("Acceleration (rad/s²)")

plt.grid(True)


# Damping torque

plt.subplot(4, 1, 4)

plt.plot(time, damping_torque)

plt.title("Damping Torque")

plt.xlabel("Time (seconds)")

plt.ylabel("Torque (N.m)")

plt.grid(True)


plt.tight_layout()

plt.show()