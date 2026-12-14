import numpy as np
import matplotlib.pyplot as plt

# ==========================================
# ENGINE GIMBAL SIMULATOR
# PHASE 6.5.2
# ==========================================

# Coordinate convention:
# Positive theta = Tilt right
# Negative theta = Tilt left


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
# ENGINE PARAMETERS
# ==========================================

thrust = 2000

engine_distance = 2

gimbal_angle_degrees = 5

gimbal_angle = np.radians(gimbal_angle_degrees)


# ==========================================
# TORQUE CALCULATION
# ==========================================

# Engine location relative to COM
rx = 0
ry = -engine_distance

# Thrust components in spacecraft coordinates
fx_body = thrust * np.sin(gimbal_angle)

fy_body = thrust * np.cos(gimbal_angle)


# Project-specific torque convention
torque = (ry * fx_body) - (rx * fy_body)


# ==========================================
# ANGULAR ACCELERATION
# ==========================================

angular_acceleration = torque / moment_of_inertia


# ==========================================
# DISPLAY INITIAL CALCULATIONS
# ==========================================

print("====================================")
print("ENGINE GIMBAL SIMULATOR")
print("====================================")

print(f"Mass: {mass} kg")

print(f"Moment of Inertia: {moment_of_inertia:.4f} kg.m^2")

print(f"Engine Thrust: {thrust} N")

print(f"Gimbal Angle: {gimbal_angle_degrees} degrees")

print(f"Horizontal Thrust (Body): {fx_body:.4f} N")

print(f"Vertical Thrust (Body): {fy_body:.4f} N")

print(f"Engine Torque: {torque:.4f} N.m")

print(f"Angular Acceleration: {angular_acceleration:.6f} rad/s^2")


# ==========================================
# SIMULATION PARAMETERS
# ==========================================

dt = 0.02

simulation_time = 5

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

    # Constant gimbal angle
    alpha[i] = angular_acceleration

    # Update angular velocity
    omega[i + 1] = omega[i] + alpha[i] * dt

    # Update spacecraft orientation
    theta[i + 1] = theta[i] + omega[i + 1] * dt

    # Update time
    time[i + 1] = time[i] + dt


alpha[-1] = angular_acceleration


# ==========================================
# FINAL RESULTS
# ==========================================

print("\n====================================")
print("SIMULATION RESULTS")
print("====================================")

print(f"Final Orientation: {np.degrees(theta[-1]):.4f} degrees")

print(f"Final Angular Velocity: {omega[-1]:.6f} rad/s")

print(f"Final Angular Acceleration: {alpha[-1]:.6f} rad/s^2")


# ==========================================
# VISUALIZATION
# ==========================================

plt.figure(figsize=(10, 9))


# Orientation
plt.subplot(3, 1, 1)

plt.plot(time, np.degrees(theta))

plt.title("Spacecraft Orientation")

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