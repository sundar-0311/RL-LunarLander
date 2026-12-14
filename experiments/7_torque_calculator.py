import numpy as np

# ==========================================
# TORQUE CALCULATOR
# PHASE 6.3
# ==========================================

# Our convention:
# Positive theta = clockwise (tilt right)
# Negative theta = anticlockwise (tilt left)


# ==========================================
# TORQUE CALCULATION FUNCTION
# ==========================================

def calculate_torque(rx, ry, fx, fy):

    # Torque using our project convention
    torque = (ry * fx) - (rx * fy)

    return torque


# ==========================================
# EXPERIMENT 1
# FORCE APPLIED AT TOP
# ==========================================

print("\nEXPERIMENT 1: FORCE AT TOP")

rx = 0
ry = 2

fx = 10
fy = 0

torque = calculate_torque(rx, ry, fx, fy)

print("Torque:", torque, "N.m")

print("Direction: Clockwise / Tilt Right")


# ==========================================
# EXPERIMENT 2
# FORCE APPLIED AT BOTTOM
# ==========================================

print("\nEXPERIMENT 2: FORCE AT BOTTOM")

rx = 0
ry = -2

fx = 10
fy = 0

torque = calculate_torque(rx, ry, fx, fy)

print("Torque:", torque, "N.m")

print("Direction: Anticlockwise / Tilt Left")


# ==========================================
# EXPERIMENT 3
# FORCE APPLIED THROUGH COM
# ==========================================

print("\nEXPERIMENT 3: FORCE THROUGH CENTRE OF MASS")

rx = 0
ry = 0

fx = 10
fy = 0

torque = calculate_torque(rx, ry, fx, fy)

print("Torque:", torque, "N.m")

print("Direction: No Rotation")


# ==========================================
# EXPERIMENT 4
# FORCE AT AN ANGLE
# ==========================================

print("\nEXPERIMENT 4: ANGLED FORCE")

rx = 2
ry = 1

fx = 10
fy = 5

torque = calculate_torque(rx, ry, fx, fy)

print("Torque:", torque, "N.m")


# ==========================================
# EXPERIMENT 5
# DIFFERENT MOMENT ARM
# ==========================================

print("\nEXPERIMENT 5: INCREASED MOMENT ARM")

rx = 0
ry = 4

fx = 10
fy = 0

torque = calculate_torque(rx, ry, fx, fy)

print("Torque:", torque, "N.m")


print("\n================================")
print("TORQUE EXPERIMENTS COMPLETED")
print("================================")