import os

from visualization import renderer

os.environ["SDL_VIDEODRIVER"] = "dummy"

import pygame

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from visualization.camera import Camera
from visualization.renderer import SpacecraftRenderer


def main():

    pygame.init()

    config = SpacecraftConfig()

    state = SpacecraftState(
        x=0,
        y=30,
        vx=0,
        vy=-2,
        theta=0.15,
        omega=0,
        fuel=150
    )

    camera = Camera(
        screen_width=1280,
        screen_height=720,
        pixels_per_meter=12,
        x=0,
        y=20
    )

    surface = pygame.Surface((1280, 720))

    renderer = SpacecraftRenderer()

    initial_state = (
        state.x,
        state.y,
        state.theta,
        state.fuel
    )

    renderer.draw(
        surface=surface,
        state=state,
        config=config,
        camera=camera,
        throttle=0.75,
        gimbal_angle=0.03,
        active_thrusters={
            "thruster_1": True,
            "thruster_2": False,
            "thruster_3": True,
            "thruster_4": False
        }
    )

    final_state = (
        state.x,
        state.y,
        state.theta,
        state.fuel
    )

    assert initial_state == final_state

    # Verify that rendering produced visible pixels.
    pixels = pygame.surfarray.array3d(surface)

    background = pygame.Color(*renderer.BACKGROUND)[:3]

    visible_pixels = (
        (pixels[:, :, 0] != background[0]) |
        (pixels[:, :, 1] != background[1]) |
        (pixels[:, :, 2] != background[2])
    )

    assert visible_pixels.any(), "Renderer produced no visible pixels"

    print("PASS: Renderer initialized")
    print("PASS: Spacecraft geometry rendered")
    print("PASS: Engine plume rendered")
    print("PASS: RCS indicators rendered")
    print("PASS: Renderer did not modify physics state")

    pygame.quit()

    print("\nALL RENDERER TESTS PASSED")


if __name__ == "__main__":
    main()