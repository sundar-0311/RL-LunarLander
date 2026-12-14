from estimation import EstimatedState


print("=" * 50)
print("ESTIMATED STATE VALIDATION")
print("=" * 50)


# TEST 1: DEFAULT STATE

print("\nTEST 1: DEFAULT STATE")

state = EstimatedState()

assert state.x == 0.0
assert state.y == 0.0
assert state.vx == 0.0
assert state.vy == 0.0

print("Default state initialized correctly.")
print("RESULT: PASS")


# TEST 2: CUSTOM STATE

print("\nTEST 2: CUSTOM ESTIMATED STATE")

state = EstimatedState(
    x=10.0,
    y=100.0,
    vx=2.0,
    vy=-5.0,
    theta=0.1,
    omega=0.02,
    time=1.5
)

print(f"X: {state.x}")
print(f"Y: {state.y}")
print(f"VX: {state.vx}")
print(f"VY: {state.vy}")
print(f"Theta: {state.theta}")
print(f"Omega: {state.omega}")
print(f"Time: {state.time}")

print("RESULT: PASS")


# TEST 3: INVALID POSITION

print("\nTEST 3: INVALID POSITION")

try:

    EstimatedState(x=float("nan"))

    print("RESULT: FAIL")

except ValueError:

    print("Invalid position correctly rejected.")
    print("RESULT: PASS")


# TEST 4: INVALID TIME

print("\nTEST 4: INVALID TIME")

try:

    EstimatedState(time=-1.0)

    print("RESULT: FAIL")

except ValueError:

    print("Negative time correctly rejected.")
    print("RESULT: PASS")


# TEST 5: INFINITE VELOCITY

print("\nTEST 5: INFINITE VELOCITY")

try:

    EstimatedState(vx=float("inf"))

    print("RESULT: FAIL")

except ValueError:

    print("Infinite velocity correctly rejected.")
    print("RESULT: PASS")


print("\n" + "=" * 50)
print("ALL ESTIMATED STATE TESTS COMPLETED")
print("=" * 50)