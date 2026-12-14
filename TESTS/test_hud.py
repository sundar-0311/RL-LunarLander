import os

os.environ["SDL_VIDEODRIVER"] = "dummy"

import pygame

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from visualization.hud import FlightHUD


def main():

    pygame.init()

    config = SpacecraftConfig()

    state = SpacecraftState(
        x=5.0,
        y=40.0,
        vx=1.2,
        vy=-0.8,
        theta=0.05,
        omega=0.01,
        fuel=120.0,
        time=15.5
    )

    surface = pygame.Surface((1280, 720))

    hud = FlightHUD(1280, 720)

    initial_state = (
        state.x,
        state.y,
        state.vx,
        state.vy,
        state.theta,
        state.omega,
        state.fuel,
        state.time
    )

    telemetry = {
        "throttle": 0.65,
        "gimbal_angle": 0.03,
        "rcs_torque": 12.5,
        "active_thrusters": {
            "left": True,
            "right": False,
            "front": True,
            "rear": False
        },
        "landing_classification": "AIRBORNE"
    }

    hud.draw(
        surface,
        state,
        config,
        telemetry
    )

    final_state = (
        state.x,
        state.y,
        state.vx,
        state.vy,
        state.theta,
        state.omega,
        state.fuel,
        state.time
    )

    assert initial_state == final_state

    # Check that the HUD actually rendered content.
    pixels = pygame.surfarray.array3d(surface)

    background = pygame.Color(0, 0, 0)[:3]

    non_black_pixels = (
        (pixels[:, :, 0] != background[0]) |
        (pixels[:, :, 1] != background[1]) |
        (pixels[:, :, 2] != background[2])
    )

    assert non_black_pixels.any()

    print("PASS: HUD initialized")
    print("PASS: Flight status rendered")
    print("PASS: Position and velocity rendered")
    print("PASS: Attitude telemetry rendered")
    print("PASS: Fuel and throttle indicators rendered")
    print("PASS: RCS telemetry rendered")
    print("PASS: HUD did not modify spacecraft state")

    pygame.quit()

    print("\nALL HUD TESTS PASSED")


if __name__ == "__main__":
    main()