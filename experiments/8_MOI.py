import numpy as np
import matplotlib.pyplot as plt

# ==========================================
# MOMENT OF INERTIA CALCULATOR
# PHASE 6.4
# ==========================================


# ==========================================
# FUNCTION 1: MOMENT OF INERTIA
# ==========================================

def calculate_moment_of_inertia(mass, width, height):

    I = (1 / 12) * mass * (width**2 + height**2)

    return I


# ==========================================
# FUNCTION 2: ANGULAR ACCELERATION
# ==========================================

def calculate_angular_acceleration(torque, moment_of_inertia):

    alpha = torque / moment_of_inertia

    return alpha


# ==========================================
# SPACECRAFT PARAMETERS
# ==========================================

mass = 1000       # kg

width = 2         # metres

height = 4        # metres

torque = 20       # N.m


# ==========================================
# CALCULATIONS
# ==========================================

I = calculate_moment_of_inertia(
    mass,
    width,
    height
)

alpha = calculate_angular_acceleration(
    torque,
    I
)


# ==========================================
# DISPLAY RESULTS
# ==========================================

print("===================================")
print("MOMENT OF INERTIA CALCULATIONS")
print("===================================")

print(f"Mass: {mass} kg")

print(f"Width: {width} m")

print(f"Height: {height} m")

print(f"Applied Torque: {torque} N.m")

print(f"Moment of Inertia: {I:.4f} kg.m^2")

print(f"Angular Acceleration: {alpha:.6f} rad/s^2")

print("===================================")


# ==========================================
# EXPERIMENT 1: DIFFERENT MASSES
# ==========================================

masses = [500, 1000, 1500, 2000]

accelerations = []

for m in masses:

    inertia = calculate_moment_of_inertia(
        m,
        width,
        height
    )

    a = calculate_angular_acceleration(
        torque,
        inertia
    )

    accelerations.append(a)


plt.figure(figsize=(8, 5))

plt.plot(masses, accelerations, marker='o')

plt.title("Effect of Mass on Angular Acceleration")

plt.xlabel("Spacecraft Mass (kg)")

plt.ylabel("Angular Acceleration (rad/s²)")

plt.grid(True)

plt.show()


# ==========================================
# EXPERIMENT 2: DIFFERENT DIMENSIONS
# ==========================================

heights = [2, 3, 4, 5, 6]

inertias = []

for h in heights:

    inertia = calculate_moment_of_inertia(
        mass,
        width,
        h
    )

    inertias.append(inertia)


plt.figure(figsize=(8, 5))

plt.plot(heights, inertias, marker='o')

plt.title("Effect of Spacecraft Height on Moment of Inertia")

plt.xlabel("Spacecraft Height (m)")

plt.ylabel("Moment of Inertia (kg.m²)")

plt.grid(True)

plt.show()


# ==========================================
# EXPERIMENT 3: DIFFERENT TORQUES
# ==========================================

torques = [10, 20, 30, 40, 50]

angular_accelerations = []

for t in torques:

    a = calculate_angular_acceleration(
        t,
        I
    )

    angular_accelerations.append(a)


plt.figure(figsize=(8, 5))

plt.plot(torques, angular_accelerations, marker='o')

plt.title("Effect of Torque on Angular Acceleration")

plt.xlabel("Torque (N.m)")

plt.ylabel("Angular Acceleration (rad/s²)")

plt.grid(True)

plt.show()


print("\nALL EXPERIMENTS COMPLETED")