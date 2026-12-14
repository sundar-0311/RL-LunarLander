import numpy as np
import matplotlib.pyplot as plt

# ==========================================
# ROTATIONAL MOTION SIMULATOR
# PHASE 6.2
# ==========================================


# ==========================================
# SIMULATION PARAMETERS
# ==========================================

initial_theta = 0.0       # radians
initial_omega = 0.0       # rad/s

angular_acceleration = 0.5  # rad/s^2

dt = 0.02
simulation_time = 10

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

theta[0] = initial_theta
omega[0] = initial_omega
alpha[0] = angular_acceleration


# ==========================================
# ROTATIONAL SIMULATION
# ==========================================

for i in range(steps):

    # Angular acceleration
    alpha[i] = angular_acceleration

    # Update angular velocity
    omega[i + 1] = omega[i] + alpha[i] * dt

    # Update angular displacement
    theta[i + 1] = theta[i] + omega[i + 1] * dt

    # Update time
    time[i + 1] = time[i] + dt

    alpha[-1] = angular_acceleration
# ==========================================
# FINAL RESULTS
# ==========================================

print("================================")
print("ROTATIONAL SIMULATION RESULTS")
print("================================")

print(f"Initial orientation: {initial_theta:.4f} rad")

print(f"Final orientation: {theta[-1]:.4f} rad")

print(f"Final orientation: {np.degrees(theta[-1]):.2f} degrees")

print(f"Final angular velocity: {omega[-1]:.4f} rad/s")

print(f"Angular acceleration: {angular_acceleration:.4f} rad/s^2")

print("================================")


# ==========================================
# VISUALIZATION
# ==========================================

plt.figure(figsize=(12, 9))


# Angular displacement
plt.subplot(3, 1, 1)

plt.plot(time, np.degrees(theta))

plt.title("Angular Displacement")
plt.ylabel("Angle (degrees)")
plt.grid(True)


# Angular velocity
plt.subplot(3, 1, 2)

plt.plot(time, omega)

plt.title("Angular Velocity")
plt.ylabel("Angular Velocity (rad/s)")
plt.grid(True)


# Angular acceleration
plt.subplot(3, 1, 3)

plt.plot(time, alpha)

plt.title("Angular Acceleration")
plt.xlabel("Time (seconds)")
plt.ylabel("Angular Acceleration (rad/s²)")
plt.grid(True)


plt.tight_layout()

plt.show()