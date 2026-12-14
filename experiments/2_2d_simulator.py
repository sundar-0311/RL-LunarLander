import numpy as np

# Physical parameters
mass = 1000
gravity = 1.62

# Engine parameters
thrust = 2000
theta = 30

# Simulation parameters
dt = 0.02
simulation_time = 10

# Initial position
x = 0
y = 100

# Initial velocity
vx = 0
vy = 0

theta_rad = np.radians(theta)

Tx = thrust * np.sin(theta_rad)
Ty = thrust * np.cos(theta_rad)

ax = Tx / mass
ay = (Ty - mass * gravity) / mass

time = 0
while time < simulation_time:
    
    # Update velocity
    vx = vx + ax * dt
    vy = vy + ay * dt

    # Update position
    x = x + vx * dt
    y = y + vy * dt

    # Update time
    time += dt

print("Final horizontal position:", x)
print("Final vertical position:", y)

print("Final horizontal velocity:", vx)
print("Final vertical velocity:", vy)