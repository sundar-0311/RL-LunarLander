from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from physics.translation import update_translation


config = SpacecraftConfig()

state = SpacecraftState(
    x=0,
    y=100,
    vx=0,
    vy=0,
    theta=0,
    omega=0,
    fuel=200,
    time=0
)

result = update_translation(
    state=state,
    config=config,
    thrust=0,
    thrust_angle=0,
    external_force_x=10,
    external_force_y=0
)

print("EXTERNAL FORCE TEST")
print("===================")

print("External X Force:", result["external_force_x"])
print("Horizontal Acceleration:", result["ax"])
print("Vertical Acceleration:", result["ay"])

print("Horizontal Velocity:", state.vx)
print("Vertical Velocity:", state.vy)

print("Horizontal Position:", state.x)
print("Vertical Position:", state.y)